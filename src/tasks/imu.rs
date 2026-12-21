use core::sync::atomic::Ordering;

#[cfg(not(feature = "quiet-logs"))]
use embassy_time::Instant;

use crate::{
    actuators::dshot::state::link_at,
    config::{Frame, GYRO_FILTER_CUTOFF_HZ, Imu, MOTOR_POLE_PAIRS, frame, imu},
    filters::{
        dynamic_notch::{DynamicNotch, DynamicNotchConfig},
        gyro::GyroFilter,
        rpm_filter::{self, RpmFilter},
    },
    sensors::ImuError,
    state::{SYSTEM, State, SystemErrorFlags},
    sync::{
        CONTROL_SAMPLE_SIGNAL, IMU_ALIVE, IMU_COMPUTE_SUM_US, IMU_MAX_COMPUTE_US, IMU_SAMPLES,
        IMU_TICKS, ImuProducer, MAX_DYN_US,
    },
    types::ControlSample,
};

#[embassy_executor::task]
pub async fn imu_task(
    mut imu: imu::Calibrated,
    imu_rate_hz: f32,
    mut producer: ImuProducer,
    divisor: u32,
) {
    let mut gyro_filter = GyroFilter::new(imu_rate_hz, GYRO_FILTER_CUTOFF_HZ);

    const MOTORS: usize = <frame::Concrete as Frame>::MOTOR_COUNT;
    const SLOTS: usize = MOTORS * rpm_filter::HARMONICS;
    let mut rpm_filter = RpmFilter::<SLOTS>::new(imu_rate_hz);
    let mut dyn_notch = DynamicNotch::new(imu_rate_hz, DynamicNotchConfig::default());

    let mut first_sample = true;

    let mut counter: u32 = 0;
    let mut seq: u32 = 0;

    loop {
        let burst = match imu.read_burst().await {
            Ok(b) => {
                if first_sample {
                    first_sample = false;
                    crate::sync::IMU_LATE_READS.store(0, Ordering::Relaxed);
                }
                IMU_ALIVE.store(true, Ordering::Relaxed);
                IMU_TICKS.fetch_add(1, Ordering::Relaxed);
                SYSTEM.clear_system_error(SystemErrorFlags::IMU_FAILURE);
                b
            }
            Err(ImuError::Timeout) => {
                crate::sync::INT_TIMEOUTS.fetch_add(1, Ordering::Relaxed);
                continue;
            }
            Err(ImuError::Spi(e)) => {
                defmt::warn!("IMU error: {:?}", defmt::Debug2Format(&e));
                SYSTEM.add_system_error(SystemErrorFlags::IMU_FAILURE);
                SYSTEM.set_state(State::Failsafe);
                return;
            }
        };

        #[cfg(not(feature = "quiet-logs"))]
        let compute_start = Instant::now();

        let hz: [Option<f32>; MOTORS] = core::array::from_fn(|i| {
            link_at(i)
                .and_then(|link| link.latest())
                .map(|t| t.erpm as f32 / 60.0 / MOTOR_POLE_PAIRS)
        });

        rpm_filter.update(&hz);

        let filtered_gyro = rpm_filter.apply(burst.gyro);
        #[cfg(not(feature = "quiet-logs"))]
        let dyn_start = Instant::now();
        let filtered_gyro = dyn_notch.process(filtered_gyro);
        #[cfg(not(feature = "quiet-logs"))]
        MAX_DYN_US.fetch_max(dyn_start.elapsed().as_micros() as u32, Ordering::Relaxed);
        let filtered_gyro = gyro_filter.apply(filtered_gyro);
        let _ = producer.enqueue(burst);
        counter += 1;
        if counter >= divisor {
            counter = 0;
            seq = seq.wrapping_add(1);

            let val = ControlSample {
                gyro: filtered_gyro,
                seq,
            };

            CONTROL_SAMPLE_SIGNAL.signal(val);
        }

        #[cfg(not(feature = "quiet-logs"))]
        {
            let compute_us = compute_start.elapsed().as_micros() as u32;
            IMU_MAX_COMPUTE_US.fetch_max(compute_us, Ordering::Relaxed);
            IMU_COMPUTE_SUM_US.fetch_add(compute_us, Ordering::Relaxed);
            IMU_SAMPLES.fetch_add(1, Ordering::Relaxed);
        }
    }
}
