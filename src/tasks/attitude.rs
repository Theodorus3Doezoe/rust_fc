use core::sync::atomic::Ordering;

use embassy_time::{Duration, Instant, Timer};

use crate::{
    controllers::p_controller::AngleController,
    filters::vqf,
    state::{ArmBlockFlags, FlightMode, SYSTEM},
    sync::{
        ATT_LATE, ATT_TICKS, AtomicRates, ImuConsumer, SP_TS_US, VQF_COMPUTE_SUM_US, VQF_MAX_US,
        VQF_SLOW_UPDATES, VQF_UPDATES,
    },
    types::{ImuBurst, Rates, Vec3},
};

#[embassy_executor::task]
pub async fn attitude_task(
    mut consumer: ImuConsumer,
    pilot_input: &'static AtomicRates,
    rate_setpoints: &'static AtomicRates,
    attitude_rate_hz: f32,
    initial_accel: Vec3,
) {
    const MAX_YAW_RATE: f32 = f32::to_radians(180.0);
    const MAX_TILT_RATE: f32 = f32::to_radians(180.0);
    const MAX_RATE_RAD_S: f32 = f32::to_radians(180.0);

    let dt_ns = libm::roundf(1_000_000_000.0 / attitude_rate_hz) as u64;
    let vqf_dt = core::time::Duration::from_nanos(dt_ns);
    let period = Duration::from_nanos(dt_ns);
    let mut vqf = vqf::VqfFilter::new(vqf_dt, initial_accel);
    let mut next = Instant::now() + period;

    let roll_kp: f32 = 6.0;
    let pitch_kp: f32 = 6.0;

    let roll_controller = AngleController::new(roll_kp, MAX_TILT_RATE);
    let pitch_controller = AngleController::new(pitch_kp, MAX_TILT_RATE);

    let mut last_att_log = Instant::now();
    let cycles_per_us = (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1);
    let mut attitude_ready_cleared = false;

    loop {
        Timer::at(next).await;
        let start = Instant::now();

        // Niet inhalen. De oude `Ticker::every(1ms)` vuurde bij achterstand
        // meteen opnieuw, waardoor deze taak de executor volledig kon
        // bezetten en de receiver staarde (seconden vertraging).
        if start >= next + period {
            ATT_LATE.fetch_add(1, Ordering::Relaxed);
            next = start + period;
        } else {
            next += period;
        }

        let mut count = 0u32;
        let mut sum_gyro = Rates::default();
        let mut sum_accel = Vec3::default();

        while let Some(sample) = consumer.dequeue() {
            sum_accel.x += sample.accel.x;
            sum_accel.y += sample.accel.y;
            sum_accel.z += sample.accel.z;

            sum_gyro.roll += sample.gyro.roll;
            sum_gyro.pitch += sample.gyro.pitch;
            sum_gyro.yaw += sample.gyro.yaw;

            count += 1;
        }

        if count == 0 {
            continue;
        }

        let inv = 1.0 / count as f32;

        let avg = ImuBurst {
            accel: Vec3 {
                x: sum_accel.x * inv,
                y: sum_accel.y * inv,
                z: sum_accel.z * inv,
            },
            gyro: Rates {
                roll: sum_gyro.roll * inv,
                pitch: sum_gyro.pitch * inv,
                yaw: sum_gyro.yaw * inv,
            },
        };

        let mode = SYSTEM.get_flight_mode();
        let armed = SYSTEM.is_armed();

        // VQF draait altijd zolang we disarmed zijn (voor de tilt-check en
        // zodat de oriëntatie al convergent is bij het armen), en in armed
        // Angle-mode. In armed Rate-mode is oriëntatie ongebruikt.
        #[cfg(feature = "vqf-bench")]
        let run_vqf = true;
        #[cfg(not(feature = "vqf-bench"))]
        let run_vqf = !armed || mode == FlightMode::Angle;

        let (roll, pitch, yaw) = if run_vqf {
            let start_cycles = cortex_m::peripheral::DWT::cycle_count();
            #[cfg(feature = "vqf-solo")]
            let orientation = cortex_m::interrupt::free(|_| vqf.update(avg));
            #[cfg(not(feature = "vqf-solo"))]
            let orientation = vqf.update(avg);
            let elapsed =
                cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start_cycles);
            let us = elapsed / cycles_per_us;
            VQF_MAX_US.fetch_max(us, Ordering::Relaxed);
            if us > 80 {
                VQF_SLOW_UPDATES.fetch_add(1, Ordering::Relaxed);
            }
            VQF_COMPUTE_SUM_US.fetch_add(us, Ordering::Relaxed);
            VQF_UPDATES.fetch_add(1, Ordering::Relaxed);
            let (roll, pitch, yaw) = orientation.euler_angles();
            (roll, pitch, yaw)
        } else {
            (0.0, 0.0, 0.0)
        };

        // Eenmaal per seconde de VQF-hoek tonen zolang we disarmed zijn.
        // Zo kun je controleren of "plat" ook echt ~0° is; in Angle mode is
        // dit de referentie waar de craft naartoe regelt.
        if !armed && last_att_log.elapsed() >= Duration::from_secs(1) {
            last_att_log = Instant::now();
            #[cfg(not(feature = "quiet-logs"))]
            defmt::info!(
                "[ATT] roll={} pitch={} yaw={}",
                roll.to_degrees(),
                pitch.to_degrees(),
                yaw.to_degrees()
            );
        }

        if !armed {
            let max_tilt_rad = 25.0_f32.to_radians();
            if roll.abs() > max_tilt_rad || pitch.abs() > max_tilt_rad {
                SYSTEM.add_arm_error(ArmBlockFlags::TOO_TILTED);
            } else {
                SYSTEM.clear_arm_error(ArmBlockFlags::TOO_TILTED);
            }
        }

        if run_vqf && !attitude_ready_cleared {
            SYSTEM.clear_arm_error(ArmBlockFlags::ATTITUDE_NOT_READY);
            attitude_ready_cleared = true;
        }

        let stick = pilot_input.get();
        let set_rates = if mode == FlightMode::Angle {
            Rates {
                roll: roll_controller.update(stick.roll, roll),
                pitch: pitch_controller.update(stick.pitch, pitch),
                yaw: stick.yaw * MAX_YAW_RATE,
            }
        } else {
            // Rate-mode: volle stick = MAX_RATE_RAD_S (180°/s), net als Angle.
            // Voorheen was dit de genormaliseerde stick (max 1 rad/s).
            Rates {
                roll: stick.roll * MAX_RATE_RAD_S,
                pitch: stick.pitch * MAX_RATE_RAD_S,
                yaw: stick.yaw * MAX_RATE_RAD_S,
            }
        };

        rate_setpoints.set(set_rates);
        SP_TS_US.store(Instant::now().as_micros() as u32, Ordering::Relaxed);
        ATT_TICKS.fetch_add(1, Ordering::Relaxed);

        // Diagnose (alleen bij debugging aanzetten; `defmt` blokkeert
        // interrupts en hoort niet in de armed-control-loop):
        // defmt::info!(
        //     "[ATT] euler=({},{}) sp=({},{},{})",
        //     roll.to_degrees(),
        //     pitch.to_degrees(),
        //     set_rates.roll,
        //     set_rates.pitch,
        //     set_rates.yaw,
        // );
    }
}
