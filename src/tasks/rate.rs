use core::sync::atomic::Ordering;

use crate::sync::{
    CONTROL_SAMPLE_SIGNAL, MISSED_CONTROL_TICKS, RATE_COMPUTE_SUM_US, RATE_MAX_COMPUTE_US,
    RATE_SAMPLES,
};

/// Minimale baseline: wacht op control-samples en meet alleen de handoff.
#[embassy_executor::task]
pub async fn rate_task() {
    let mut last_seq: Option<u32> = None;
    let cycles_per_us = (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1);

    loop {
        let sample = CONTROL_SAMPLE_SIGNAL.wait().await;
        let start_cycles = cortex_m::peripheral::DWT::cycle_count();

        if let Some(last) = last_seq {
            let delta = sample.seq.wrapping_sub(last);
            if delta > 1 {
                MISSED_CONTROL_TICKS.fetch_add(delta - 1, Ordering::Relaxed);
            }
        }
        last_seq = Some(sample.seq);
        RATE_SAMPLES.fetch_add(1, Ordering::Relaxed);

        // Houd de gyro-waarde in leven zonder verder control-werk.
        let _ = sample.gyro;

        let elapsed_cycles = cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start_cycles);
        let compute_us = elapsed_cycles / cycles_per_us;
        RATE_MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
        RATE_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);
    }
}
