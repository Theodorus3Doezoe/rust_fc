#![no_std]
#![no_main]
use defmt_rtt as _;
use panic_probe as _;

mod actuators;
mod boards;
mod config;
mod controllers;
mod diag;
mod filters;
mod frames;
mod mixers;
mod platform;
mod receiver;
mod sensors;
mod state;
mod sync;
mod tasks;
mod types;

use embassy_executor::Spawner;

use crate::{
    state::{SYSTEM, State},
    sync::{AtomicF32, AtomicRates},
    tasks::{
        imu::imu_task, notch_worker::notch_worker_task, rate::rate_task, rx::receiver_task,
        safety_task::safety,
    },
};

// Setpoints komen later van attitude (stap 2b); throttle/pilot input komen van de receiver.
static THROTTLE: AtomicF32 = AtomicF32::new(0.0);
static PILOT_INPUT: AtomicRates = AtomicRates::new();
static RATE_SETPOINTS: AtomicRates = AtomicRates::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let platform = platform::Platform::init().await;
    SYSTEM.set_state(State::Disarmed);

    spawner.spawn(safety().unwrap());
    platform
        .rate_spawner
        .spawn(imu_task(platform.imu, platform.imu_rate_hz, platform.control_divisor).unwrap());
    platform.rx_spawner.spawn(
        receiver_task(platform.rx, &THROTTLE, &PILOT_INPUT).unwrap(),
    );
    platform.aux_spawner.spawn(
        rate_task(
            platform.frame,
            &RATE_SETPOINTS,
            &THROTTLE,
            platform.control_rate_hz,
        )
        .unwrap(),
    );
    spawner.spawn(notch_worker_task().unwrap());
}
