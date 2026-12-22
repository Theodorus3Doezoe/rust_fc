//! Latency-/gezondheidsdiagnose.
//!
//! Tijdens het armen wordt er (bijna) niet gelogd: `defmt` schrijft met een
//! critical section en kan de P0-rate-loop laten wachten. In plaats daarvan
//! houden we per arm-sessie goedkope tellers bij en printen we bij het
//! disarmen één samenvatting.

use core::sync::atomic::Ordering;

use embassy_time::Instant;

use crate::sync::*;

pub fn now_us() -> u32 {
    Instant::now().as_micros() as u32
}

/// Begin van een nieuwe arm-sessie: tellers en maxima wissen.
pub fn reset_session() {
    RATE_SAMPLES.store(0, Ordering::Relaxed);
    RATE_COMPUTE_SUM_US.store(0, Ordering::Relaxed);
    MAX_INPUT_AGE_US.store(0, Ordering::Relaxed);
    MAX_SP_AGE_US.store(0, Ordering::Relaxed);
    RC_FRAMES.store(0, Ordering::Relaxed);
    RC_BYTES.store(0, Ordering::Relaxed);
    RC_BAD.store(0, Ordering::Relaxed);
    RC_MAX_GAP_US.store(0, Ordering::Relaxed);
    RC_LAST_US.store(0, Ordering::Relaxed);
    RC_MAX_BACKLOG.store(0, Ordering::Relaxed);
    ATT_TICKS.store(0, Ordering::Relaxed);
    ATT_LATE.store(0, Ordering::Relaxed);
    RX_LOSSES.store(0, Ordering::Relaxed);
    RX_MAX_LOSS_US.store(0, Ordering::Relaxed);
    RX_LOSS_TOTAL_US.store(0, Ordering::Relaxed);
    SERVO_MIN_US.store(u32::MAX, Ordering::Relaxed);
    SERVO_MAX_US.store(0, Ordering::Relaxed);
    INT_TIMEOUTS.store(0, Ordering::Relaxed);
    IMU_LATE_READS.store(0, Ordering::Relaxed);
    MISSED_CONTROL_TICKS.store(0, Ordering::Relaxed);
    IMU_MAX_COMPUTE_US.store(0, Ordering::Relaxed);
    IMU_COMPUTE_SUM_US.store(0, Ordering::Relaxed);
    IMU_SAMPLES.store(0, Ordering::Relaxed);
    RATE_MAX_COMPUTE_US.store(0, Ordering::Relaxed);
    RATE_SLOW_UPDATES.store(0, Ordering::Relaxed);
    MAX_DYN_US.store(0, Ordering::Relaxed);
    DYN_MAX_ACCUM_US.store(0, Ordering::Relaxed);
    DYN_MAX_ANALYSIS_US.store(0, Ordering::Relaxed);
    DYN_MAX_POWER_US.store(0, Ordering::Relaxed);
    DYN_MAX_PEAKS_US.store(0, Ordering::Relaxed);
    DYN_MAX_TRACK_US.store(0, Ordering::Relaxed);
    DYN_MAX_APPLY_US.store(0, Ordering::Relaxed);
    DYN_POWER_RUNS.store(0, Ordering::Relaxed);
    DYN_PEAKS_RUNS.store(0, Ordering::Relaxed);
    DYN_REQUESTS_SENT.store(0, Ordering::Relaxed);
    DYN_COEFF_UPDATES.store(0, Ordering::Relaxed);
    VQF_MAX_US.store(0, Ordering::Relaxed);
    VQF_MAX_GYRO_US.store(0, Ordering::Relaxed);
    VQF_MAX_ACCEL_US.store(0, Ordering::Relaxed);
    VQF_SLOW_UPDATES.store(0, Ordering::Relaxed);
    VQF_COMPUTE_SUM_US.store(0, Ordering::Relaxed);
    VQF_UPDATES.store(0, Ordering::Relaxed);
    ESC_RAW_SAMPLES.store(0, Ordering::Relaxed);
    ESC_DECODED.store(0, Ordering::Relaxed);
    RPM_COEFF_UPDATES.store(0, Ordering::Relaxed);
    SESSION_START_US.store(now_us(), Ordering::Relaxed);
}

/// Eén compacte regel met de cijfers van de afgelopen arm-sessie.
pub fn dump_session() {
    let start = SESSION_START_US.load(Ordering::Relaxed);
    if start == 0 {
        return;
    }
    let now = now_us();
    let dur_ms = now.wrapping_sub(start) / 1000;
    if dur_ms < 50 {
        return;
    }

    let secs = dur_ms as u64;
    let rate_samples = RATE_SAMPLES.load(Ordering::Relaxed);
    let att_ticks = ATT_TICKS.load(Ordering::Relaxed);
    let rc_frames = RC_FRAMES.load(Ordering::Relaxed);

    let rate_hz = (rate_samples as u64 * 1000) / secs;
    let att_hz = (att_ticks as u64 * 1000) / secs;
    let rc_hz = (rc_frames as u64 * 1000) / secs;

    let compute_sum = RATE_COMPUTE_SUM_US.load(Ordering::Relaxed) as u64;
    let load_pct = (compute_sum * 100) / (secs * 1000);
    let comp_avg = if rate_samples > 0 {
        (compute_sum / rate_samples as u64) as u32
    } else {
        0
    };

    let imu_samples = IMU_SAMPLES.load(Ordering::Relaxed);
    let imu_compute_sum = IMU_COMPUTE_SUM_US.load(Ordering::Relaxed) as u64;
    let imu_load_pct = (imu_compute_sum * 100) / (secs * 1000);
    let imu_comp_avg = if imu_samples > 0 {
        (imu_compute_sum / imu_samples as u64) as u32
    } else {
        0
    };

    let servo_min_raw = SERVO_MIN_US.load(Ordering::Relaxed);
    let servo_min = if servo_min_raw == u32::MAX {
        0
    } else {
        servo_min_raw
    };
    let servo_max = SERVO_MAX_US.load(Ordering::Relaxed);

    defmt::info!(
        "[PID] roll={} pitch={} yaw={}",
        PID_VALS[0].get(),
        PID_VALS[1].get(),
        PID_VALS[2].get()
    );

    defmt::info!(
        "[DIAG] dur={}ms | rc={}Hz gapMax={}ms bad={} backlogMax={}B | rxLoss={} rxMaxLoss={}ms rxLossTot={}ms | servo={}-{}us | att={}Hz late={} | rate={}Hz load={}% compAvg={}us | imuLoad={}% imuCompAvg={}us imuCompMax={}us | inAgeMax={}ms spAgeMax={}ms | rateCompMax={}us dynMax={}us (acc={} pwr={} pk={} trk={} app={} upd={}) intTo={} lateReads={} missedCtrl={}",
        dur_ms,
        rc_hz as u32,
        RC_MAX_GAP_US.load(Ordering::Relaxed) / 1000,
        RC_BAD.load(Ordering::Relaxed),
        RC_MAX_BACKLOG.load(Ordering::Relaxed),
        RX_LOSSES.load(Ordering::Relaxed),
        RX_MAX_LOSS_US.load(Ordering::Relaxed) / 1000,
        RX_LOSS_TOTAL_US.load(Ordering::Relaxed) / 1000,
        servo_min,
        servo_max,
        att_hz as u32,
        ATT_LATE.load(Ordering::Relaxed),
        rate_hz as u32,
        load_pct,
        comp_avg,
        imu_load_pct,
        imu_comp_avg,
        IMU_MAX_COMPUTE_US.load(Ordering::Relaxed),
        MAX_INPUT_AGE_US.load(Ordering::Relaxed) / 1000,
        MAX_SP_AGE_US.load(Ordering::Relaxed) / 1000,
        RATE_MAX_COMPUTE_US.load(Ordering::Relaxed),
        MAX_DYN_US.load(Ordering::Relaxed),
        DYN_MAX_ACCUM_US.load(Ordering::Relaxed),
        DYN_MAX_POWER_US.load(Ordering::Relaxed),
        DYN_MAX_PEAKS_US.load(Ordering::Relaxed),
        DYN_MAX_TRACK_US.load(Ordering::Relaxed),
        DYN_MAX_APPLY_US.load(Ordering::Relaxed),
        DYN_COEFF_UPDATES.load(Ordering::Relaxed),
        INT_TIMEOUTS.load(Ordering::Relaxed),
        IMU_LATE_READS.load(Ordering::Relaxed),
        MISSED_CONTROL_TICKS.load(Ordering::Relaxed),
    );
}
