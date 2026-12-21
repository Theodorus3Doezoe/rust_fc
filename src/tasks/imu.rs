use core::sync::atomic::Ordering;

use crate::{
    config::{Imu, imu},
    sensors::ImuError,
    state::{SYSTEM, State, SystemErrorFlags},
    sync::{CONTROL_SAMPLE_SIGNAL, IMU_ALIVE, IMU_TICKS},
    types::ControlSample,
};

/// Minimale baseline: alleen IMU lezen en elke `divisor`-de sample doorgeven.
#[embassy_executor::task]
pub async fn imu_task(mut imu: imu::Calibrated, divisor: u32) {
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

        counter += 1;
        if counter >= divisor {
            counter = 0;
            seq = seq.wrapping_add(1);
            CONTROL_SAMPLE_SIGNAL.signal(ControlSample {
                gyro: burst.gyro,
                seq,
            });
        }
    }
}
