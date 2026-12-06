use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant, Timer};

use crate::sync::{IMU_TICKS, INT_TIMEOUTS, MAX_COMPUTE_US, MAX_DYN_US, MAX_LOOP_US};

#[embassy_executor::task]
pub async fn safety() {
    // Echte stall-detectie: de rate-task moet de teller laten oplopen.
    // Timer::after (i.p.v. Ticker) voorkomt inhaal-bursts na een onderbreking.
    let mut last = IMU_TICKS.load(Ordering::Relaxed);
    let mut report_ticks = last;
    let mut report_time = Instant::now();

    loop {
        Timer::after(Duration::from_millis(20)).await;

        let now = IMU_TICKS.load(Ordering::Relaxed);
        if now == last {
            defmt::warn!("IMU stalled (ticks={})", now);
        }
        last = now;

        // Eens per seconde een diagnose-regel.
        let elapsed = report_time.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let delta = now.wrapping_sub(report_ticks);
            let elapsed_us = elapsed.as_micros().max(1);
            let hz = (delta as u64 * 1_000_000) / elapsed_us;

            defmt::info!(
                "rate {} Hz | int_timeouts {} | max_loop {} us | max_compute {} us | max_dyn {} us",
                hz,
                INT_TIMEOUTS.swap(0, Ordering::Relaxed),
                MAX_LOOP_US.swap(0, Ordering::Relaxed),
                MAX_COMPUTE_US.swap(0, Ordering::Relaxed),
                MAX_DYN_US.swap(0, Ordering::Relaxed),
            );

            report_ticks = now;
            report_time = Instant::now();
        }
    }
}
