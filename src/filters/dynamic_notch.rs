//! Dynamic notch filter: finds narrow-band resonances in the gyro spectrum and
//! puts notch filters on them.
//!
//! This is the same job as Betaflight's "multi dynamic notch": RPM filtering
//! removes motor noise, the low-pass removes the noise floor, and whatever
//! fixed peaks remain (frame, antenna, camera mount, bent prop) are tracked
//! here and notched out.
//!
//! The spectrum comes from [`crate::filters::sdft`]:
//!
//! - the gyro is averaged down to ~1.3 kHz (anti-alias + cheap analysis),
//! - one SDFT per axis runs over a 72-sample window (~18.5 Hz bins),
//! - a few windows are averaged, the strongest local maxima in
//!   `[min_hz, max_hz]` are picked per axis,
//! - up to `count` biquad notches per axis run at the full gyro rate.
//!
//! Each gyro sample only costs one SDFT update (O(bins)), so the work is
//! spread over the loop instead of blocking it with a big FFT once in a while.
//!
//! Feed it the signal you want it to *look at*. In a Betaflight-style chain
//! that is the gyro after the RPM filter; a very low low-pass in front of it
//! will hide the resonances it is supposed to find.

use biquad::{Coefficients, ToHertz, Type};
use core::sync::atomic::Ordering;
#[cfg(feature = "dyn-timing")]
use cortex_m::peripheral::DWT;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use libm::{ceilf, floorf};

use super::notch::Notch;
use super::sdft::{BINS as SDFT_BINS, SdftBank, WINDOW as SDFT_WINDOW};
use crate::sync::{
    DYN_COEFF_UPDATES, DYN_PEAKS_RUNS, DYN_POWER_RUNS, DYN_REQUESTS_SENT, DYN_RESPONSE_READY,
};
#[cfg(feature = "dyn-timing")]
use crate::sync::{
    DYN_MAX_ACCUM_US, DYN_MAX_ANALYSIS_US, DYN_MAX_APPLY_US, DYN_MAX_PEAKS_US,
    DYN_MAX_POWER_US, DYN_MAX_TRACK_US,
};
use crate::types::Rates;

/// Request for the low-priority worker to compute new notch coefficients.
#[derive(Clone, Copy)]
pub struct NotchRequest {
    pub axis: u8,
    pub slot: u8,
    pub f: f32,
    pub fs: f32,
    pub q: f32,
}

/// Prepared coefficients from the worker; `None` clears a pending request.
#[derive(Clone, Copy)]
pub struct NotchResponse {
    pub axis: u8,
    pub slot: u8,
    pub f: f32,
    pub coeffs: Option<Coefficients<f32>>,
}

pub static DYN_NOTCH_REQUESTS: Channel<CriticalSectionRawMutex, NotchRequest, 8> = Channel::new();
pub static DYN_NOTCH_RESPONSES: Channel<CriticalSectionRawMutex, NotchResponse, 8> =
    Channel::new();

#[cfg(feature = "dyn-timing")]
#[inline]
fn cycles_to_us(cycles: u32) -> u32 {
    cycles / (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1)
}

/// Target analysis rate. 8 kHz / 6 = 1333 Hz, so a bin is ~18.5 Hz.
const TARGET_ANALYSIS_HZ: f32 = 1333.0;

/// Maximum number of tracked peaks (and notches) per axis.
pub const DYN_NOTCH_COUNT_MAX: usize = 4;

#[derive(Clone, Copy, Debug)]
pub struct DynamicNotchConfig {
    /// Number of notches per axis. 1-2 is enough when RPM filtering is active.
    pub count: usize,
    /// Notch quality factor (higher = narrower, less delay).
    pub q: f32,
    /// Lowest frequency the notches may track.
    pub min_hz: f32,
    /// Highest frequency the notches may track.
    pub max_hz: f32,
    /// A bin must exceed the band mean by this factor to count as a peak.
    pub peak_ratio: f32,
    /// Minimum spacing between two tracked peaks.
    pub min_separation_hz: f32,
    /// PT1 smoothing of the power spectrum (0..1). Averaging a few windows
    /// kills the variance of a single short DFT, which stops noise spikes
    /// from being mistaken for resonances.
    pub power_smoothing: f32,
    /// PT1 smoothing of the tracked centre frequency (0..1, higher = faster).
    pub track_smoothing: f32,
    /// Recompute a notch only when the centre moved more than this percentage.
    pub update_percent: f32,
}

impl Default for DynamicNotchConfig {
    fn default() -> Self {
        Self {
            count: 2,
            q: 3.0,
            min_hz: 100.0,
            max_hz: 600.0,
            peak_ratio: 4.5,
            min_separation_hz: 40.0,
            power_smoothing: 0.3,
            track_smoothing: 0.5,
            update_percent: 5.0,
        }
    }
}

#[derive(Clone, Copy)]
enum AnalysisState {
    Idle,
    Power,
    Peaks,
    Track,
}

pub struct DynamicNotch {
    cfg: DynamicNotchConfig,
    /// Rate the notches run at (the gyro/PID rate).
    fs: f32,
    /// Rate of the decimated analysis stream.
    fs_analysis: f32,
    /// Number of gyro samples averaged into one analysis sample.
    decim: usize,
    decim_count: usize,
    decim_acc: [f32; 3],
    /// One decimated sample waiting to be pushed into the 3 SDFT channels, one axis per gyro sample.
    pending_sdft_sample: Option<[f32; 3]>,
    pending_sdft_axis: usize,
    pending_sdft_ready: bool,
    sdft: SdftBank<3>,
    /// Instantaneous bin powers and the window-averaged spectrum.
    power: [f32; SDFT_BINS],
    avg_power: [[f32; SDFT_BINS]; 3],
    avg_valid: [bool; 3],
    /// Welke as de volgende analyse doet (round-robin, één as per venster).
    analysis_axis: usize,
    /// Welke notch-slot de volgende analyse bijwerkt (round-robin).
    track_slot: usize,
    /// State machine: één analysestap per loop i.p.v. één grote burst.
    analysis_state: AnalysisState,
    analysis_pending: bool,
    chosen_k: [usize; DYN_NOTCH_COUNT_MAX],
    chosen_n: usize,
    threshold: f32,
    k_min: usize,
    k_max: usize,
    sep: usize,
    notches: [[Notch; DYN_NOTCH_COUNT_MAX]; 3],
    center_hz: [[f32; DYN_NOTCH_COUNT_MAX]; 3],
    /// Per notch: true while the worker is calculating new coefficients.
    pending: [[bool; DYN_NOTCH_COUNT_MAX]; 3],
}

impl DynamicNotch {
    pub fn new(fs: f32, cfg: DynamicNotchConfig) -> Self {
        let cfg = DynamicNotchConfig {
            count: cfg.count.clamp(1, DYN_NOTCH_COUNT_MAX),
            ..cfg
        };

        let decim = {
            let d = (fs / TARGET_ANALYSIS_HZ + 0.5) as usize;
            if d < 1 { 1 } else { d }
        };
        let fs_analysis = fs / decim as f32;

        let park = cfg.max_hz.clamp(1.0, fs * 0.49);
        let coeffs =
            Coefficients::<f32>::from_params(Type::Notch, fs.hz(), park.hz(), cfg.q).unwrap();

        Self {
            cfg,
            fs,
            fs_analysis,
            decim,
            decim_count: 0,
            decim_acc: [0.0; 3],
            pending_sdft_sample: None,
            pending_sdft_axis: 0,
            pending_sdft_ready: false,
            sdft: SdftBank::new(),
            power: [0.0; SDFT_BINS],
            avg_power: [[0.0; SDFT_BINS]; 3],
            avg_valid: [false; 3],
            analysis_axis: 0,
            track_slot: 0,
            analysis_state: AnalysisState::Idle,
            analysis_pending: false,
            chosen_k: [0; DYN_NOTCH_COUNT_MAX],
            chosen_n: 0,
            threshold: 0.0,
            k_min: 1,
            k_max: 1,
            sep: 1,
            notches: core::array::from_fn(|_| {
                core::array::from_fn(|_| Notch::from_coeffs(coeffs))
            }),
            center_hz: [[park; DYN_NOTCH_COUNT_MAX]; 3],
            pending: [[false; DYN_NOTCH_COUNT_MAX]; 3],
        }
    }

    /// Analyse one gyro sample and return it with the dynamic notches applied.
    ///
    /// The analysis runs on the input, before the notches, so it keeps seeing
    /// the resonances it is trying to remove.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn process(&mut self, gyro: Rates) -> Rates {
        if DYN_RESPONSE_READY.load(Ordering::Acquire) {
            self.apply_ready_coeffs();
        }

        #[cfg(feature = "dyn-timing")]
        let t0 = DWT::cycle_count();
        self.accumulate([gyro.roll, gyro.pitch, gyro.yaw]);
        #[cfg(feature = "dyn-timing")]
        let t1 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_ACCUM_US.fetch_max(cycles_to_us(t1.wrapping_sub(t0)), Ordering::Relaxed);

        self.analysis_step();
        if matches!(self.analysis_state, AnalysisState::Track) {
            self.track_step();
        }
        #[cfg(feature = "dyn-timing")]
        let t2 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_ANALYSIS_US
            .fetch_max(cycles_to_us(t2.wrapping_sub(t1)), Ordering::Relaxed);

        let out = self.apply_only(gyro);
        #[cfg(feature = "dyn-timing")]
        let t3 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_APPLY_US.fetch_max(cycles_to_us(t3.wrapping_sub(t2)), Ordering::Relaxed);
        out
    }

    /// Baseline helper: apply the parked notches only (no analysis/SDFT).
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn apply_only(&mut self, gyro: Rates) -> Rates {
        let mut out = gyro;
        for slot in 0..self.cfg.count {
            out.roll = self.notches[0][slot].apply(out.roll);
            out.pitch = self.notches[1][slot].apply(out.pitch);
            out.yaw = self.notches[2][slot].apply(out.yaw);
        }
        out
    }

    /// Baseline helper: SDFT accumulate only (no Power/Peaks/Track analysis) + apply.
    #[inline(never)]
    pub fn process_accumulate_only(&mut self, gyro: Rates) -> Rates {
        self.accumulate([gyro.roll, gyro.pitch, gyro.yaw]);
        self.apply_only(gyro)
    }

    /// Baseline helper: SDFT accumulate + Power/Peaks analysis (no Track/requests) + apply.
    #[inline(never)]
    pub fn process_power_peaks_only(&mut self, gyro: Rates) -> Rates {
        #[cfg(feature = "dyn-timing")]
        let t0 = DWT::cycle_count();
        self.accumulate([gyro.roll, gyro.pitch, gyro.yaw]);
        #[cfg(feature = "dyn-timing")]
        let t1 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_ACCUM_US.fetch_max(cycles_to_us(t1.wrapping_sub(t0)), Ordering::Relaxed);

        self.analysis_step();
        if matches!(self.analysis_state, AnalysisState::Track) {
            self.analysis_axis = (self.analysis_axis + 1) % 3;
            self.analysis_state = AnalysisState::Idle;
        }
        #[cfg(feature = "dyn-timing")]
        let t2 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_ANALYSIS_US
            .fetch_max(cycles_to_us(t2.wrapping_sub(t1)), Ordering::Relaxed);

        let out = self.apply_only(gyro);
        #[cfg(feature = "dyn-timing")]
        let t3 = DWT::cycle_count();
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_APPLY_US.fetch_max(cycles_to_us(t3.wrapping_sub(t2)), Ordering::Relaxed);
        out
    }

    /// Currently tracked centre frequencies `[roll, pitch, yaw][slot]`.
    /// Handy for logging while tuning.
    #[allow(dead_code)]
    pub fn center_frequencies(&self) -> [[f32; DYN_NOTCH_COUNT_MAX]; 3] {
        self.center_hz
    }

    /// Apply coefficients prepared by the low-priority worker task.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn apply_ready_coeffs(&mut self) {
        if !DYN_RESPONSE_READY.load(Ordering::Acquire) {
            return;
        }
        while let Ok(resp) = DYN_NOTCH_RESPONSES.try_receive() {
            let axis = resp.axis as usize;
            let slot = resp.slot as usize;
            if axis >= 3 || slot >= self.cfg.count {
                continue;
            }
            if let Some(coeffs) = resp.coeffs {
                self.notches[axis][slot].set_coeffs(coeffs);
                self.center_hz[axis][slot] = resp.f;
                DYN_COEFF_UPDATES.fetch_add(1, Ordering::Relaxed);
            }
            self.pending[axis][slot] = false;
        }
        DYN_RESPONSE_READY.store(false, Ordering::Release);
    }

    /// Average `decim` gyro samples into one analysis sample, push it through
    /// the SDFT, and every full window look for peaks.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn accumulate(&mut self, v: [f32; 3]) {
        // Push one axis of the previous decimated sample per gyro sample.
        // This keeps the SDFT average work equal but spreads the peak over 3 samples.
        if let Some(sample) = self.pending_sdft_sample {
            let axis = self.pending_sdft_axis;
            if self.sdft.push_channel(axis, sample[axis]) {
                self.pending_sdft_ready = true;
            }
            self.pending_sdft_axis += 1;
            if self.pending_sdft_axis >= 3 {
                self.pending_sdft_sample = None;
                if self.pending_sdft_ready {
                    self.analysis_pending = true;
                    self.pending_sdft_ready = false;
                }
            }
        }

        for (acc, x) in self.decim_acc.iter_mut().zip(v) {
            *acc += x;
        }
        self.decim_count += 1;
        if self.decim_count < self.decim {
            return;
        }
        self.decim_count = 0;

        let inv = 1.0 / self.decim as f32;
        let sample = [
            self.decim_acc[0] * inv,
            self.decim_acc[1] * inv,
            self.decim_acc[2] * inv,
        ];
        self.decim_acc = [0.0; 3];

        // Flush an unfinished sample if decim is ever smaller than 3.
        while let Some(pending) = self.pending_sdft_sample {
            let axis = self.pending_sdft_axis;
            if self.sdft.push_channel(axis, pending[axis]) {
                self.pending_sdft_ready = true;
            }
            self.pending_sdft_axis += 1;
            if self.pending_sdft_axis >= 3 {
                self.pending_sdft_sample = None;
                if self.pending_sdft_ready {
                    self.analysis_pending = true;
                    self.pending_sdft_ready = false;
                }
            }
        }

        self.pending_sdft_sample = Some(sample);
        self.pending_sdft_axis = 0;
    }

    /// Hot path: advance the analysis state machine by one step.
    ///
    /// The actual Power/Peaks/Track work lives in separate non-inlined
    /// functions so the per-sample Idle path stays small and stable.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn analysis_step(&mut self) {
        match self.analysis_state {
            AnalysisState::Idle => {
                if !self.analysis_pending {
                    return;
                }
                self.analysis_pending = false;

                let cfg = self.cfg;
                let bin_hz = self.fs_analysis / SDFT_WINDOW as f32;
                let mut k_min = ceilf(cfg.min_hz / bin_hz) as usize;
                if k_min < 1 {
                    k_min = 1;
                }
                let mut k_max = floorf(cfg.max_hz / bin_hz) as usize;
                let k_max_limit = SDFT_BINS - 2;
                if k_max > k_max_limit {
                    k_max = k_max_limit;
                }
                if k_max < k_min {
                    return;
                }

                self.k_min = k_min;
                self.k_max = k_max;
                self.sep = {
                    let s = (cfg.min_separation_hz / bin_hz + 0.5) as usize;
                    if s < 1 { 1 } else { s }
                };
                self.analysis_state = AnalysisState::Power;
            }

            AnalysisState::Power => self.power_step(),
            AnalysisState::Peaks => self.peaks_step(),
            AnalysisState::Track => {}
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn power_step(&mut self) {
        let cfg = self.cfg;
        #[cfg(feature = "dyn-timing")]
        let start = DWT::cycle_count();
        DYN_POWER_RUNS.fetch_add(1, Ordering::Relaxed);
        let axis = self.analysis_axis;
        self.sdft.channel(axis).powers_into(&mut self.power);

        if self.avg_valid[axis] {
            let a = cfg.power_smoothing;
            for k in 0..SDFT_BINS {
                let p = self.power[k];
                let avg = &mut self.avg_power[axis][k];
                *avg += a * (p - *avg);
            }
        } else {
            for k in 0..SDFT_BINS {
                self.avg_power[axis][k] = self.power[k];
            }
            self.avg_valid[axis] = true;
        }

        let mut mean = 0.0;
        for k in self.k_min..=self.k_max {
            mean += self.avg_power[axis][k];
        }
        mean /= (self.k_max - self.k_min + 1) as f32;
        self.threshold = mean * cfg.peak_ratio;
        self.chosen_n = 0;
        self.analysis_state = AnalysisState::Peaks;
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_POWER_US.fetch_max(
            cycles_to_us(DWT::cycle_count().wrapping_sub(start)),
            Ordering::Relaxed,
        );
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn peaks_step(&mut self) {
        let cfg = self.cfg;
        #[cfg(feature = "dyn-timing")]
        let start = DWT::cycle_count();
        DYN_PEAKS_RUNS.fetch_add(1, Ordering::Relaxed);
        let axis = self.analysis_axis;
        let mut chosen_n = 0usize;

        while chosen_n < cfg.count {
            let mut best_k = 0usize;
            let mut best_p = self.threshold;
            let mut found = false;

            for k in self.k_min..=self.k_max {
                let p = self.avg_power[axis][k];
                if p <= best_p {
                    continue;
                }
                if !(p > self.avg_power[axis][k - 1]
                    && p >= self.avg_power[axis][k + 1])
                {
                    continue;
                }

                let mut too_close = false;
                for j in 0..chosen_n {
                    let d = if k > self.chosen_k[j] {
                        k - self.chosen_k[j]
                    } else {
                        self.chosen_k[j] - k
                    };
                    if d < self.sep {
                        too_close = true;
                        break;
                    }
                }
                if too_close {
                    continue;
                }

                best_p = p;
                best_k = k;
                found = true;
            }

            if !found {
                break;
            }

            self.chosen_k[chosen_n] = best_k;
            chosen_n += 1;
        }

        self.chosen_n = chosen_n;
        self.track_slot = 0;
        self.analysis_state = AnalysisState::Track;
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_PEAKS_US.fetch_max(
            cycles_to_us(DWT::cycle_count().wrapping_sub(start)),
            Ordering::Relaxed,
        );
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn track_step(&mut self) {
        let cfg = self.cfg;
        #[cfg(feature = "dyn-timing")]
        let start = DWT::cycle_count();
        let axis = self.analysis_axis;
        let bin_hz = self.fs_analysis / SDFT_WINDOW as f32;

        if self.track_slot < cfg.count {
            let slot = self.track_slot;
            let target = if slot < self.chosen_n {
                self.chosen_k[slot] as f32 * bin_hz
            } else {
                cfg.max_hz
            };
            self.track(axis, slot, target);
            self.track_slot += 1;
        } else {
            self.analysis_axis = (self.analysis_axis + 1) % 3;
            self.analysis_state = AnalysisState::Idle;
        }
        #[cfg(feature = "dyn-timing")]
        DYN_MAX_TRACK_US.fetch_max(
            cycles_to_us(DWT::cycle_count().wrapping_sub(start)),
            Ordering::Relaxed,
        );
    }

    /// Move one notch towards `target_hz`, smoothed and rate-limited, and
    /// update its biquad coefficients when it moved enough.
    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn track(&mut self, axis: usize, slot: usize, target_hz: f32) {
        let cfg = self.cfg;
        let max = cfg.max_hz.min(self.fs * 0.49);
        let min = cfg.min_hz.min(max);

        let target = target_hz.clamp(min, max);
        let old = self.center_hz[axis][slot];
        let f = (old + cfg.track_smoothing * (target - old)).clamp(min, max);

        let delta = if f > old { f - old } else { old - f };
        if delta / old.max(1.0) * 100.0 <= cfg.update_percent {
            return;
        }
        if self.pending[axis][slot] {
            return;
        }

        let request = NotchRequest {
            axis: axis as u8,
            slot: slot as u8,
            f,
            fs: self.fs,
            q: cfg.q,
        };
        if DYN_NOTCH_REQUESTS.try_send(request).is_ok() {
            DYN_REQUESTS_SENT.fetch_add(1, Ordering::Relaxed);
            self.pending[axis][slot] = true;
        }
    }
}
