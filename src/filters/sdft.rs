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
            // Fold the per-sample decay into the twiddle tables to save two
            // multiplications per bin per update.
            cos[k] = cosf(a) * DECAY;
            sin[k] = sinf(a) * DECAY;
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
            let re = self.re[k];
            let im = self.im[k];
            let c = self.cos[k]; // DECAY * cos(w)
            let s = self.sin[k]; // DECAY * sin(w)

            // DECAY * (re + jim) * (c - js) + diff
            self.re[k] = re * c + im * s + diff;
            self.im[k] = im * c - re * s;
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

    /// Power of every bin, written directly into `out` to avoid a temporary
    /// array copy (and a flash memcpy call in the hot path).
    pub fn powers_into(&self, out: &mut [f32; BINS]) {
        for k in 0..BINS {
            out[k] = self.power(k);
        }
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

    /// Push one channel independently (used to spread SDFT work over samples).
    pub fn push_channel(&mut self, i: usize, x: f32) -> bool {
        self.channels[i].push(x)
    }
}

impl<const CHANNELS: usize> Default for SdftBank<CHANNELS> {
    fn default() -> Self {
        Self::new()
    }
}
