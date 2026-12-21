use biquad::{Coefficients, ToHertz, Type};
use core::array::from_fn;
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::sync::RPM_COEFF_UPDATES;
use crate::types::Rates;

use super::notch::Notch;

#[derive(Clone, Copy)]
pub struct RpmNotchRequest {
    pub slot: u8,
    pub f: f32,
    pub fs: f32,
    pub q: f32,
}

#[derive(Clone, Copy)]
pub struct RpmNotchResponse {
    pub slot: u8,
    pub f: f32,
    pub coeffs: Option<Coefficients<f32>>,
}

pub static RPM_NOTCH_REQUESTS: Channel<CriticalSectionRawMutex, RpmNotchRequest, 8> =
    Channel::new();
pub static RPM_NOTCH_RESPONSES: Channel<CriticalSectionRawMutex, RpmNotchResponse, 8> =
    Channel::new();
pub static RPM_RESPONSE_READY: AtomicBool = AtomicBool::new(false);

/// Coefficientberekening in RAM zodat de worker geen flash-cache kan vervuilen
/// met de biquad-code (de libm sin/cos-aanroepen blijven flash).
#[inline(never)]
#[unsafe(link_section = ".data")]
pub fn compute_notch_coeffs(fs: f32, f: f32, q: f32) -> Option<Coefficients<f32>> {
    Coefficients::from_params(Type::Notch, fs.hz(), f.hz(), q).ok()
}

pub struct RpmFilter<const SLOTS: usize> {
    notches: [[Notch; SLOTS]; 3],
    fs: f32,
    q: f32,
    f0: [f32; SLOTS],
    pending: [bool; SLOTS],
    next: usize,
}

pub const HARMONICS: usize = 2;

impl<const SLOTS: usize> RpmFilter<SLOTS> {
    pub fn new(fs: f32) -> Self {
        let q = 3.0;
        let coeffs = Coefficients::from_params(Type::Notch, fs.hz(), 100.0.hz(), q).unwrap();

        Self {
            notches: from_fn(|_| from_fn(|_| Notch::from_coeffs(coeffs))),
            fs,
            q,
            f0: [100.0; SLOTS],
            pending: [false; SLOTS],
            next: 0,
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn update(&mut self, freqs: &[Option<f32>]) {
        if RPM_RESPONSE_READY.load(Ordering::Acquire) {
            self.apply_ready_coeffs();
        }

        let slot = self.next % SLOTS;
        self.next = self.next.wrapping_add(1);

        if self.pending[slot] {
            return;
        }

        let motor = slot / HARMONICS;
        let h = slot % HARMONICS;
        let Some(base) = freqs.get(motor).copied().flatten() else {
            return;
        };

        let f = (base * (h + 1) as f32).min(self.fs * 0.45);
        if f <= 1.0 {
            return;
        }

        if ((f - self.f0[slot]) / self.f0[slot] * 100.0).abs() <= 5.0 {
            return;
        }

        let request = RpmNotchRequest {
            slot: slot as u8,
            f,
            fs: self.fs,
            q: self.q,
        };
        if RPM_NOTCH_REQUESTS.try_send(request).is_ok() {
            self.pending[slot] = true;
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    fn apply_ready_coeffs(&mut self) {
        if !RPM_RESPONSE_READY.load(Ordering::Acquire) {
            return;
        }
        while let Ok(resp) = RPM_NOTCH_RESPONSES.try_receive() {
            let slot = resp.slot as usize;
            if slot >= SLOTS {
                continue;
            }
            if let Some(coeffs) = resp.coeffs {
                for axis in 0..3 {
                    self.notches[axis][slot].set_coeffs(coeffs);
                }
                self.f0[slot] = resp.f;
                RPM_COEFF_UPDATES.fetch_add(1, Ordering::Relaxed);
            }
            self.pending[slot] = false;
        }
        RPM_RESPONSE_READY.store(false, Ordering::Release);
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn apply(&mut self, gyro: Rates) -> Rates {
        let mut out = gyro;
        for n in &mut self.notches[0] {
            out.roll = n.apply(out.roll);
        }
        for n in &mut self.notches[1] {
            out.pitch = n.apply(out.pitch);
        }
        for n in &mut self.notches[2] {
            out.yaw = n.apply(out.yaw);
        }
        out
    }
}
