use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant, Timer};

use crate::state::SYSTEM;
use crate::sync::{
    DYN_COEFF_UPDATES, DYN_MAX_ACCUM_US, DYN_MAX_ANALYSIS_US, DYN_MAX_APPLY_US,
    DYN_MAX_PEAKS_US, DYN_MAX_POWER_US, DYN_MAX_TRACK_US, DYN_PEAKS_RUNS, DYN_POWER_RUNS,
    DYN_REQUESTS_SENT, IMU_COMPUTE_SUM_US, IMU_LATE_READS, IMU_MAX_COMPUTE_US, IMU_TICKS,
    ATT_LATE, ATT_TICKS, ESC_DECODED, ESC_RAW_SAMPLES, INT_TIMEOUTS, MAX_DYN_US,
    MISSED_CONTROL_TICKS, RATE_COMPUTE_SUM_US, RATE_MAX_COMPUTE_US, RATE_SAMPLES,
    RATE_SLOW_UPDATES, RC_BAD,
    RC_FRAMES, RPM_COEFF_UPDATES, RX_LOSSES, VQF_COMPUTE_SUM_US, VQF_MAX_ACCEL_US,
    VQF_MAX_GYRO_US, VQF_MAX_US, VQF_SLOW_UPDATES, VQF_UPDATES,
};

#[embassy_executor::task]
pub async fn safety() {
    // Under quiet-logs: eerst 1 s laten settelen (opstart/RX-log), daarna 30 s stil meten.
    #[cfg(feature = "quiet-logs")]
    {
        Timer::after(Duration::from_secs(1)).await;
        // Gooi opstart-maxima/tellers weg zodat de meting pas nu begint.
        crate::diag::reset_session();
    }

    // Echte stall-detectie: de rate-task moet de teller laten oplopen.
    // Timer::after (i.p.v. Ticker) voorkomt inhaal-bursts na een onderbreking.
    let mut last = IMU_TICKS.load(Ordering::Relaxed);
    let mut report_ticks = last;
    let mut report_time = Instant::now();
    let mut last_stall_warn = Instant::now();
    let mut prev_imu_compute_sum = IMU_COMPUTE_SUM_US.load(Ordering::Relaxed);
    let mut prev_rate_samples = RATE_SAMPLES.load(Ordering::Relaxed);
    let mut prev_rate_compute_sum = RATE_COMPUTE_SUM_US.load(Ordering::Relaxed);
    let mut prev_vqf_updates = VQF_UPDATES.load(Ordering::Relaxed);
    let mut prev_vqf_compute_sum = VQF_COMPUTE_SUM_US.load(Ordering::Relaxed);

    loop {
        Timer::after(Duration::from_millis(20)).await;

        let now = IMU_TICKS.load(Ordering::Relaxed);
        if now == last && last_stall_warn.elapsed() >= Duration::from_secs(1) {
            // Niet elke 20 ms loggen: dat is op zichzelf een CPU-stall.
            defmt::warn!("IMU stalled (ticks={})", now);
            last_stall_warn = Instant::now();
        }
        last = now;

        // Eens per seconde een diagnose-regel, maar alleen ontspannen.
        // Tijdens het armen blijven de maxima staan; die komen bij het
        // disarmen in de [DIAG]-dump.
        let elapsed = report_time.elapsed();
        #[cfg(feature = "quiet-logs")]
        const REPORT_INTERVAL_SECS: u64 = 30;
        #[cfg(not(feature = "quiet-logs"))]
        const REPORT_INTERVAL_SECS: u64 = 1;
        if elapsed >= Duration::from_secs(REPORT_INTERVAL_SECS) {
            let delta = now.wrapping_sub(report_ticks);
            let elapsed_us = elapsed.as_micros().max(1);
            let hz = (delta as u64 * 1_000_000) / elapsed_us;

            let imu_compute_sum = IMU_COMPUTE_SUM_US.load(Ordering::Relaxed);
            let imu_sum_delta = if imu_compute_sum < prev_imu_compute_sum {
                imu_compute_sum
            } else {
                imu_compute_sum - prev_imu_compute_sum
            };
            prev_imu_compute_sum = imu_compute_sum;
            let imu_comp_avg = if delta > 0 {
                imu_sum_delta / delta
            } else {
                0
            };

            let rate_samples = RATE_SAMPLES.load(Ordering::Relaxed);
            let rate_compute_sum = RATE_COMPUTE_SUM_US.load(Ordering::Relaxed);
            let rate_samples_delta = if rate_samples < prev_rate_samples {
                rate_samples
            } else {
                rate_samples - prev_rate_samples
            };
            let rate_sum_delta = if rate_compute_sum < prev_rate_compute_sum {
                rate_compute_sum
            } else {
                rate_compute_sum - prev_rate_compute_sum
            };
            prev_rate_samples = rate_samples;
            prev_rate_compute_sum = rate_compute_sum;
            let rate_comp_avg = if rate_samples_delta > 0 {
                rate_sum_delta / rate_samples_delta
            } else {
                0
            };

            let vqf_updates = VQF_UPDATES.load(Ordering::Relaxed);
            let vqf_compute_sum = VQF_COMPUTE_SUM_US.load(Ordering::Relaxed);
            let vqf_updates_delta = if vqf_updates < prev_vqf_updates {
                vqf_updates
            } else {
                vqf_updates - prev_vqf_updates
            };
            let vqf_sum_delta = if vqf_compute_sum < prev_vqf_compute_sum {
                vqf_compute_sum
            } else {
                vqf_compute_sum - prev_vqf_compute_sum
            };
            prev_vqf_updates = vqf_updates;
            prev_vqf_compute_sum = vqf_compute_sum;
            let vqf_avg = if vqf_updates_delta > 0 {
                vqf_sum_delta / vqf_updates_delta
            } else {
                0
            };

            if !SYSTEM.is_armed() {
                defmt::info!(
                    "rate {} Hz | int_timeouts {} | late {} | missed {} | imu_comp {} us (avg {}) | rate_comp {} us (avg {}) rateSlow {} | max_dyn {} us | dyn acc {} anl {} pwr {} pk {} trk {} app {} us | pwrN {} pkN {} | attN {} attLate {} vqfMax {} vqfAvg {} vqfG {} vqfA {} vqfSlow {} | rcN {} rcBad {} rxl {} | escRaw {} escOk {} rpmU {} | reqN {} | upd {}",
                    hz,
                    INT_TIMEOUTS.swap(0, Ordering::Relaxed),
                    IMU_LATE_READS.swap(0, Ordering::Relaxed),
                    MISSED_CONTROL_TICKS.swap(0, Ordering::Relaxed),
                    IMU_MAX_COMPUTE_US.swap(0, Ordering::Relaxed),
                    imu_comp_avg,
                    RATE_MAX_COMPUTE_US.swap(0, Ordering::Relaxed),
                    rate_comp_avg,
                    RATE_SLOW_UPDATES.swap(0, Ordering::Relaxed),
                    MAX_DYN_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_ACCUM_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_ANALYSIS_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_POWER_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_PEAKS_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_TRACK_US.swap(0, Ordering::Relaxed),
                    DYN_MAX_APPLY_US.swap(0, Ordering::Relaxed),
                    DYN_POWER_RUNS.swap(0, Ordering::Relaxed),
                    DYN_PEAKS_RUNS.swap(0, Ordering::Relaxed),
                    ATT_TICKS.swap(0, Ordering::Relaxed),
                    ATT_LATE.swap(0, Ordering::Relaxed),
                    VQF_MAX_US.swap(0, Ordering::Relaxed),
                    vqf_avg,
                    VQF_MAX_GYRO_US.swap(0, Ordering::Relaxed),
                    VQF_MAX_ACCEL_US.swap(0, Ordering::Relaxed),
                    VQF_SLOW_UPDATES.swap(0, Ordering::Relaxed),
                    RC_FRAMES.swap(0, Ordering::Relaxed),
                    RC_BAD.swap(0, Ordering::Relaxed),
                    RX_LOSSES.swap(0, Ordering::Relaxed),
                    ESC_RAW_SAMPLES.swap(0, Ordering::Relaxed),
                    ESC_DECODED.swap(0, Ordering::Relaxed),
                    RPM_COEFF_UPDATES.swap(0, Ordering::Relaxed),
                    DYN_REQUESTS_SENT.swap(0, Ordering::Relaxed),
                    DYN_COEFF_UPDATES.swap(0, Ordering::Relaxed),
                );
                #[cfg(all(feature = "quiet-logs", feature = "motor-bench"))]
                crate::sync::MOTOR_BENCH_STOP.store(true, Ordering::Release);
                #[cfg(feature = "quiet-logs")]
                break;
            }

            report_ticks = now;
            report_time = Instant::now();
        }
    }
}
