use core::sync::atomic::Ordering;

use embassy_time::Instant;

use crate::{
    config::{Frame, frame},
    controllers::rate_pid::RatePID,
    frames::FrameOutput,
    state::{FailsafeAction, SYSTEM, State},
    sync::{
        AtomicF32, AtomicPid, AtomicRates, CONTROL_SAMPLE_SIGNAL, INPUT_TS_US, MAX_INPUT_AGE_US,
        MAX_SP_AGE_US, MISSED_CONTROL_TICKS, PID_VALS, PITCH_AXIS, RATE_COMPUTE_SUM_US,
        RATE_MAX_COMPUTE_US, RATE_SAMPLES, ROLL_AXIS, SERVO_MAX_US, SERVO_MIN_US, SP_TS_US, Sender,
        TUNE_DIRTY, YAW_AXIS,
    },
    types::Rates,
};

#[embassy_executor::task]
pub async fn rate_task(
    mut frame: frame::Concrete,
    rate_setpoints: &'static AtomicRates,
    throttle: &'static AtomicF32,
    mut telem_tx: Sender<'static, (usize, u64)>,
    control_rate_hz: f32,
) {
    let rate_dt = 1.0 / control_rate_hz;

    let pid_conf = AtomicPid::pid_configs(control_rate_hz);
    let mut rate_pids =
        RatePID::new(pid_conf[0], pid_conf[1], pid_conf[2]).expect("Pid config invalid");

    let mut counter = 0.0;
    let mut was_failsafe = false;
    let print_after_ticks = control_rate_hz;
    let mut last_seq: Option<u32> = None;
    loop {
        let sample = CONTROL_SAMPLE_SIGNAL.wait().await;

        if let Some(last) = last_seq {
            let delta = sample.seq.wrapping_sub(last);
            if delta > 1 {
                MISSED_CONTROL_TICKS.fetch_add(delta - 1, Ordering::Relaxed);
            }
        }
        last_seq = Some(sample.seq);

        let gyro = sample.gyro;

        #[cfg(not(feature = "quiet-logs"))]
        let start = Instant::now();

        if TUNE_DIRTY.load(Ordering::Relaxed) {
            TUNE_DIRTY.swap(false, Ordering::Acquire);
            let gains = [
                PID_VALS[ROLL_AXIS].get(),
                PID_VALS[PITCH_AXIS].get(),
                PID_VALS[YAW_AXIS].get(),
            ];
            rate_pids.set_all(gains);
        }

        let current_state = SYSTEM.get_state();
        if current_state == State::Failsafe && !was_failsafe {
            defmt::warn!("Failsafe triggered");
        }
        was_failsafe = current_state == State::Failsafe;

        let mut telemetry: Option<(Rates, Rates, FrameOutput)> = None;

        match current_state {
            State::Armed => {
                let sp = rate_setpoints.get();
                let sp_now_us = Instant::now().as_micros() as u32;

                let sp_ts = SP_TS_US.load(Ordering::Relaxed);
                if sp_ts != 0 {
                    MAX_SP_AGE_US.fetch_max(sp_now_us.wrapping_sub(sp_ts), Ordering::Relaxed);
                }

                let in_ts = INPUT_TS_US.load(Ordering::Relaxed);
                if in_ts != 0 {
                    MAX_INPUT_AGE_US.fetch_max(sp_now_us.wrapping_sub(in_ts), Ordering::Relaxed);
                }

                let pid = rate_pids.update(sp, gyro, rate_dt);

                let throttle_now = throttle.get();
                // De frame-mixer stopt bij idle alleen de motoren; servo's
                // blijven actief, zodat yaw op de grond ook werkt.
                let out = frame.apply(throttle_now, pid);
                if out.servo_count > 0 {
                    let servo_us = out.servo_us[0] as u32;
                    SERVO_MIN_US.fetch_min(servo_us, Ordering::Relaxed);
                    SERVO_MAX_US.fetch_max(servo_us, Ordering::Relaxed);
                }
                telemetry = Some((sp, pid, out));

                let raw_telemetry = frame.poll_telemetry();
                for (index, raw_opt) in raw_telemetry.iter().enumerate() {
                    if let Some(raw) = raw_opt {
                        let _ = telem_tx.try_send((index, *raw));
                    }
                }
            }
            State::Disarmed | State::Init => {
                rate_pids.reset();
                let _ = frame.stop_all();
            }
            State::Failsafe => {
                rate_pids.reset();
                match SYSTEM.get_failsafe() {
                    FailsafeAction::None => {
                        let _ = frame.stop_all();
                    }
                    FailsafeAction::Land => {
                        let _ = frame.stop_all();
                    }
                }
            }
        }

        #[cfg(not(feature = "quiet-logs"))]
        {
            let compute_us = start.elapsed().as_micros() as u32;
            RATE_MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
            RATE_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);
        }
        RATE_SAMPLES.fetch_add(1, Ordering::Relaxed);

        // 1 Hz-debug alleen ontspannen (disarmed): `defmt` blokkeert
        // interrupts en hoort niet in de armed-control-loop. De cijfers van
        // een armed-sessie komen bij het disarmen in één [DIAG]-regel.
        counter += 1.0;
        if counter >= print_after_ticks {
            counter = 0.0;
            if !SYSTEM.is_armed() {
                #[cfg(not(feature = "quiet-logs"))]
                match telemetry {
                    Some((sp, pid, out)) => {
                        defmt::info!(
                            "[RATE] thr={} sp={:?} pid={:?} servo={}us",
                            throttle.get(),
                            sp,
                            pid,
                            out.servo_us[0]
                        );
                    }
                    None => {
                        defmt::info!("[RATE] state={:?} gyro={:?}", current_state, gyro);
                    }
                }
                #[cfg(feature = "quiet-logs")]
                let _ = (telemetry, current_state, gyro);
            }
        }
    }
}
