use core::sync::atomic::Ordering;

use embassy_time::Instant;

use crate::filters::dynamic_notch::{DynamicNotch, DynamicNotchConfig};
use crate::filters::rpm_filter::{self, RpmFilter};
use crate::sync::{
    AtomicPid, IMU_ALIVE, IMU_TICKS, INPUT_TS_US, MAX_COMPUTE_US, MAX_DYN_US, MAX_INPUT_AGE_US,
    MAX_LOOP_US, MAX_SP_AGE_US, RATE_COMPUTE_SUM_US, RATE_SAMPLES, SERVO_MAX_US, SERVO_MIN_US,
    SP_TS_US, Sender, TUNE_DIRTY,
};
use crate::{
    config::{Frame, GYRO_FILTER_CUTOFF_HZ, Imu, MOTOR_POLE_PAIRS, RATE_FREQ_HZ, frame, imu},
    controllers::rate_pid::RatePID,
    filters::gyro::GyroFilter,
    frames::FrameOutput,
    state::{FailsafeAction, SYSTEM, State, SystemErrorFlags},
    sync::{AtomicF32, AtomicRates, ImuProducer},
    types::Rates,
};

use crate::sync::{PID_VALS, PITCH_AXIS, ROLL_AXIS, YAW_AXIS};
#[embassy_executor::task]
pub async fn rate_task(
    mut imu: imu::Calibrated,
    mut frame: frame::Concrete,
    mut producer: ImuProducer,
    rate_setpoints: &'static AtomicRates,
    throttle: &'static AtomicF32,
    mut telem_tx: Sender<'static, (usize, u64)>,
) {
    let mut gyro_filter = GyroFilter::new(RATE_FREQ_HZ as f32, GYRO_FILTER_CUTOFF_HZ);
    const RATE_DT: f32 = 1.0 / RATE_FREQ_HZ as f32;

    let pid_conf = AtomicPid::pid_configs();
    let mut rate_pids =
        RatePID::new(pid_conf[0], pid_conf[1], pid_conf[2]).expect("Pid config invalid");

    const MOTORS: usize = <frame::Concrete as Frame>::MOTOR_COUNT;
    const SLOTS: usize = MOTORS * rpm_filter::HARMONICS;
    let mut rpm_filter = RpmFilter::<SLOTS>::new(RATE_FREQ_HZ as f32);
    let mut dyn_notch = DynamicNotch::new(RATE_FREQ_HZ as f32, DynamicNotchConfig::default());

    let mut counter = 0.0;
    let mut was_failsafe = false;

    let times_a_sec = 1.0;
    let print_after_ticks = RATE_FREQ_HZ as f32 / times_a_sec;

    loop {
        let loop_start = Instant::now();

        let burst = match imu.read_burst().await {
            Ok(b) => {
                IMU_ALIVE.store(true, Ordering::Relaxed);
                IMU_TICKS.fetch_add(1, Ordering::Relaxed);
                SYSTEM.clear_system_error(SystemErrorFlags::IMU_FAILURE);
                b
            }
            Err(e) => {
                defmt::warn!("IMU error: {:?}", defmt::Debug2Format(&e));
                SYSTEM.add_system_error(SystemErrorFlags::IMU_FAILURE);
                SYSTEM.set_state(State::Failsafe);
                return;
            }
        };

        let start = Instant::now();

        let _ = producer.enqueue(burst);

        let esc_telemetry = frame.read_telemetry();
        let hz: [Option<f32>; MOTORS] = core::array::from_fn(|i| {
            esc_telemetry
                .get(i)
                .and_then(|opt| *opt)
                .map(|t| t.erpm as f32 / 60.0 / MOTOR_POLE_PAIRS)
        });

        rpm_filter.update(&hz);

        // RPM first (motor noise), then the dynamic notch (frame resonance),
        // and the low-pass last. Analysing before the 80 Hz low-pass lets the
        // notch see resonances it would otherwise be blind to.
        let filtered_gyro = rpm_filter.apply(burst.gyro);
        let dyn_start = Instant::now();
        let filtered_gyro = dyn_notch.process(filtered_gyro);
        MAX_DYN_US.fetch_max(dyn_start.elapsed().as_micros() as u32, Ordering::Relaxed);
        let filtered_gyro = gyro_filter.apply(filtered_gyro);

        let mut telemetry: Option<(Rates, Rates, FrameOutput)> = None;

        if TUNE_DIRTY.load(Ordering::Relaxed) {
            TUNE_DIRTY.swap(false, Ordering::Acquire);
            let gains = [
                PID_VALS[ROLL_AXIS].get(),
                PID_VALS[PITCH_AXIS].get(),
                PID_VALS[YAW_AXIS].get(),
            ];
            rate_pids.set_all(gains);
            // Geen defmt-log hier: dit draait in de P0-rate-task. Een
            // RTT-write met interrupts uit kan de hele control-loop
            // bevriezen (zeker na live tuning). De TuneAck over CRSF is
            // de bevestiging.
        }

        let current_state = SYSTEM.get_state();
        if current_state == State::Failsafe && !was_failsafe {
            defmt::warn!("Failsafe triggered");
        }
        was_failsafe = current_state == State::Failsafe;
        match current_state {
            State::Armed => {
                let sp = rate_setpoints.get();
                let sp_now_us = Instant::now().as_micros() as u32;
                let sp_ts = SP_TS_US.load(Ordering::Relaxed);
                if sp_ts != 0 {
                    MAX_SP_AGE_US.fetch_max(
                        sp_now_us.wrapping_sub(sp_ts),
                        Ordering::Relaxed,
                    );
                }
                let in_ts = INPUT_TS_US.load(Ordering::Relaxed);
                if in_ts != 0 {
                    MAX_INPUT_AGE_US.fetch_max(
                        sp_now_us.wrapping_sub(in_ts),
                        Ordering::Relaxed,
                    );
                }

                let pid = rate_pids.update(sp, filtered_gyro, RATE_DT);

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
                frame.stop_all();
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

        let compute_us = start.elapsed().as_micros() as u32;
        MAX_LOOP_US.fetch_max(loop_start.elapsed().as_micros() as u32, Ordering::Relaxed);
        MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
        RATE_SAMPLES.fetch_add(1, Ordering::Relaxed);
        RATE_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);

        // 1 Hz-debug alleen ontspannen (disarmed): `defmt` blokkeert
        // interrupts en hoort niet in de armed-control-loop. De cijfers van
        // een armed-sessie komen bij het disarmen in één [DIAG]-regel.
        counter += 1.0;
        if counter >= print_after_ticks {
            counter = 0.0;
            if !SYSTEM.is_armed() {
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
                        defmt::info!(
                            "[RATE] state={:?} gyro={:?}",
                            current_state,
                            burst.gyro
                        );
                    }
                }
            }
        }

        // counter += 1.0;
        // if counter >= print_after_ticks {
        //     counter = 0.0;
        //     let avg_nanos = total_duration_nanos / print_after_ticks as u64;
        //     let avg_us = avg_nanos / 1000;
        //     let avg_frac = (avg_nanos % 1000) / 100;
        //     total_duration_nanos = 0;
        //
        //     match telemetry {
        //         Some((sp, pid, out)) => {
        //             defmt::info!(
        //                 "[RATE {}.{}µs] [ARMED] Burst: {:?} | Set: {:?} | PID: {:?}",
        //                 avg_us,
        //                 avg_frac,
        //                 burst,
        //                 sp,
        //                 pid
        //             );
        //             for i in 0..out.motor_count {
        //                 defmt::info!("[ACT] M{}: {}", i, out.motors[i as usize]);
        //             }
        //             for i in 0..out.servo_count {
        //                 defmt::info!("[ACT] S{}: {}µs", i, out.servo_us[i as usize]);
        //             }
        //             defmt::info!("[NOTCH] {:?}", hz);
        //         }
        //         None => {
        //             defmt::info!(
        //                 "[RATE {}.{}µs] [STATE: {:?}] ArmBlocks: {:?}",
        //                 avg_us,
        //                 avg_frac,
        //                 SYSTEM.get_state(),
        //                 defmt::Debug2Format(&SYSTEM.get_arm_errors())
        //             );
        //             defmt::info!(
        //                 "[ESC] ML {:?} | MR {:?}",
        //                 esc_telemetry[0],
        //                 esc_telemetry[1]
        //             );
        //
        //             defmt::info!("[NOTCH] {:?}", hz);
        //         }
        //     }
        // }
    }
}
