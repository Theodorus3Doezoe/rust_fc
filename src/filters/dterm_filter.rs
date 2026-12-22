use biquad::*;

pub struct DtermFilter {
    d_term: DirectForm2Transposed<f32>,
    prev_d_filtered: f32,
    alpha: f32,
    sample_rate_hz: f32,
    lpf1_min_hz: f32,
    lpf1_max_hz: f32,
    lpf1_expo: f32,
}

impl DtermFilter {
    pub fn new(
        sample_rate_hz: f32,
        lpf1_min_hz: f32,
        lpf1_max_hz: f32,
        lpf1_expo: f32,
        cutoff_lpf2_hz: f32,
    ) -> Self {
        let coeffs = Coefficients::<f32>::from_params(
            Type::LowPass,
            sample_rate_hz.hz(),
            cutoff_lpf2_hz.hz(),
            Q_BUTTERWORTH_F32,
        )
        .unwrap();
        let lpf1_min_hz = lpf1_min_hz.max(1.0).min(sample_rate_hz * 0.45);
        let lpf1_max_hz = lpf1_max_hz.max(lpf1_min_hz).min(sample_rate_hz * 0.45);
        let alpha = 2.0 * core::f32::consts::PI * lpf1_min_hz / sample_rate_hz;

        Self {
            d_term: DirectForm2Transposed::<f32>::new(coeffs),
            prev_d_filtered: 0.0,
            alpha,
            sample_rate_hz,
            lpf1_min_hz,
            lpf1_max_hz,
            lpf1_expo,
        }
    }

    /// Dynamische D-term LPF1 zoals Betaflight: cutoff loopt met throttle
    /// van min (idle) naar max (full), met een instelbare curve-expo.
    pub fn set_throttle(&mut self, throttle: f32) {
        let t = throttle.clamp(0.0, 1.0);
        let expo = (self.lpf1_expo / 10.0).clamp(0.0, 1.0);
        let curve = t * (1.0 - t) * expo + t;
        let cutoff_hz = self.lpf1_min_hz + (self.lpf1_max_hz - self.lpf1_min_hz) * curve;
        self.alpha = 2.0 * core::f32::consts::PI * cutoff_hz / self.sample_rate_hz;
    }

    /// Wis de filtertoestand zodat een re-arm geen oude D-term-Transient geeft.
    pub fn reset(&mut self) {
        self.prev_d_filtered = 0.0;
        self.d_term.reset_state();
    }

    pub fn apply(&mut self, raw_dterm: f32) -> f32 {
        let d_filtered = self.prev_d_filtered + self.alpha * (raw_dterm - self.prev_d_filtered);
        self.prev_d_filtered = d_filtered;
        self.d_term.run(d_filtered)
    }
}
