use core::sync::atomic::Ordering;

use crate::{
    config::{Frame, frame},
    controllers::rate_pid::RatePID,
    state::{SYSTEM, State},
    sync::{
        AtomicF32, AtomicPid, AtomicRates, CONTROL_SAMPLE_SIGNAL, INPUT_TS_US, MAX_INPUT_AGE_US,
        MAX_SP_AGE_US, MISSED_CONTROL_TICKS, RATE_COMPUTE_SUM_US, RATE_MAX_COMPUTE_US,
        RATE_SAMPLES, SP_TS_US,
    },
    types::Rates,
};
use embassy_time::Instant;

/// Rate-loop: PID + mixer + DShot-actuatie.
///
/// In `Disarmed` draait dezelfde control-pipeline met nul-setpoints en
/// throttle 0, zodat de timing van PID/mixer/DShot op de bench gemeten kan
/// worden zonder motoroutput.
#[embassy_executor::task]
pub async fn rate_task(
    mut frame: frame::Concrete,
    rate_setpoints: &'static AtomicRates,
    throttle: &'static AtomicF32,
    control_rate_hz: f32,
) {
    let rate_dt = 1.0 / control_rate_hz;
    let pid_conf = AtomicPid::pid_configs(control_rate_hz);
    let mut rate_pids =
        RatePID::new(pid_conf[0], pid_conf[1], pid_conf[2]).expect("Pid config invalid");

    let cycles_per_us = (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1);
    let mut last_seq: Option<u32> = None;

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

        match SYSTEM.get_state() {
            State::Armed => {
                let sp = rate_setpoints.get();
                let now_us = Instant::now().as_micros() as u32;
                let sp_ts = SP_TS_US.load(Ordering::Relaxed);
                if sp_ts != 0 {
                    MAX_SP_AGE_US.fetch_max(now_us.wrapping_sub(sp_ts), Ordering::Relaxed);
                }
                let in_ts = INPUT_TS_US.load(Ordering::Relaxed);
                if in_ts != 0 {
                    MAX_INPUT_AGE_US.fetch_max(now_us.wrapping_sub(in_ts), Ordering::Relaxed);
                }
                let pid = rate_pids.update(sp, sample.gyro, rate_dt);
                let _ = frame.apply(throttle.get(), pid);
            }
            State::Failsafe => {
                rate_pids.reset();
                let _ = frame.stop_all();
            }
            State::Disarmed | State::Init => {
                // Bench-testpad: doorloop PID + mixer + DShot met nul-input.
                // `frame.apply` forceert de motoren op 0 zolang throttle <= 0.05.
                rate_pids.reset();
                let pid = rate_pids.update(Rates::default(), sample.gyro, rate_dt);
                let _ = frame.apply(0.0, pid);
            }
        }

        let elapsed_cycles =
            cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start_cycles);
        let compute_us = elapsed_cycles / cycles_per_us;
        RATE_MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
        RATE_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);
    }
}
