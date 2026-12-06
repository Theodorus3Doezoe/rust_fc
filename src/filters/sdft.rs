//! Sliding DFT (SDFT) for real-time spectral analysis.
//!
//! An SDFT keeps the spectrum of the last `WINDOW` samples up to date with one
//! complex update per new sample, instead of recomputing a whole FFT every
//! time. That makes it cheap enough to run inside a flight-control loop.
//!
//! This is a single-channel `Sdft` plus an `SdftBank` for the three gyro axes.
//! Each channel has its own ring buffer, state and twiddle tables.
//!
//! The recursion is the standard sliding DFT with a small decay so the poles
//! sit just inside the unit circle; a perfect SDFT slowly drifts in `f32`.
//!
//! ```text
//! S[k] = r * W^k * S[k] + (x[n] - r^N * x[n-N])
//! ```
//!
//! `W^k = e^(-j*2*pi*k/N)`. Feed it already-decimated samples: the bin width is
//! `sample_rate / WINDOW`.

use core::f32::consts::PI;
use heapless::Deque;
use libm::{cosf, sinf};

/// Number of samples in the sliding window.
pub const WINDOW: usize = 72;
/// Bins `0..=WINDOW/2`. Bin 0 is DC, bin `WINDOW/2` is Nyquist.
pub const BINS: usize = WINDOW / 2 + 1;

/// Per-sample decay (`r`). 0.1% loss per window keeps f32 rounding bounded
/// without measurably changing the spectrum.
const DECAY: f32 = 0.999_986_1;
/// `DECAY^WINDOW`, used for the sample that leaves the window.
const DECAY_N: f32 = 0.999;

/// One real-input sliding DFT.
pub struct Sdft {
    /// Last `WINDOW` samples, oldest at the front.
    history: Deque<f32, WINDOW>,
    re: [f32; BINS],
    im: [f32; BINS],
    cos: [f32; BINS],
    sin: [f32; BINS],
    count: usize,
}

impl Sdft {
    pub fn new() -> Self {
        let mut cos = [0.0f32; BINS];
        let mut sin = [0.0f32; BINS];
        for k in 0..BINS {
            let a = 2.0 * PI * k as f32 / WINDOW as f32;
            cos[k] = cosf(a);
            sin[k] = sinf(a);
        }

        Self {
            history: Deque::new(),
            re: [0.0; BINS],
            im: [0.0; BINS],
            cos,
            sin,
            count: 0,
        }
    }

    /// Push one sample. Returns `true` when a complete window has just been
    /// processed, i.e. when the caller should analyse `powers()`.
    pub fn push(&mut self, x: f32) -> bool {
        // x[n-N]: zero while the window is still filling, then the oldest sample.
        let old = if self.history.is_full() {
            self.history.pop_front().unwrap_or(0.0)
        } else {
            0.0
        };
        let _ = self.history.push_back(x);

        let diff = x - DECAY_N * old;

        for k in 0..BINS {
            let a = self.re[k] * DECAY;
            let b = self.im[k] * DECAY;
            let c = self.cos[k];
            let s = self.sin[k];

            // (a + jb) * (c - js) + diff
            self.re[k] = a * c + b * s + diff;
            self.im[k] = b * c - a * s;
        }

        self.count += 1;
        if self.count == WINDOW {
            self.count = 0;
            true
        } else {
            false
        }
    }

    /// Power (magnitude squared) of one bin.
    pub fn power(&self, k: usize) -> f32 {
        let re = self.re[k];
        let im = self.im[k];
        re * re + im * im
    }

    /// Power of every bin.
    pub fn powers(&self) -> [f32; BINS] {
        core::array::from_fn(|k| self.power(k))
    }
}

impl Default for Sdft {
    fn default() -> Self {
        Self::new()
    }
}

/// One `Sdft` per channel, pushed in lockstep (roll/pitch/yaw).
pub struct SdftBank<const CHANNELS: usize> {
    channels: [Sdft; CHANNELS],
}

impl<const CHANNELS: usize> SdftBank<CHANNELS> {
    pub fn new() -> Self {
        Self {
            channels: core::array::from_fn(|_| Sdft::new()),
        }
    }

    /// Push one sample per channel. Returns `true` when a window completed
    /// (all channels share the same window length, so they complete together).
    pub fn push(&mut self, values: [f32; CHANNELS]) -> bool {
        let mut ready = false;
        for (channel, x) in self.channels.iter_mut().zip(values) {
            ready |= channel.push(x);
        }
        ready
    }

    pub fn channel(&self, i: usize) -> &Sdft {
        &self.channels[i]
    }
}

impl<const CHANNELS: usize> Default for SdftBank<CHANNELS> {
    fn default() -> Self {
        Self::new()
    }
}
