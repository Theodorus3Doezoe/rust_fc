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
    tasks::{
        imu::imu_task, notch_worker::notch_worker_task, rate::rate_task, safety_task::safety,
    },
};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let platform = platform::Platform::init().await;
    SYSTEM.set_state(State::Disarmed);

    spawner.spawn(safety().unwrap());
    platform
        .rate_spawner
        .spawn(imu_task(platform.imu, platform.imu_rate_hz, platform.control_divisor).unwrap());
    platform.aux_spawner.spawn(rate_task().unwrap());
    spawner.spawn(notch_worker_task().unwrap());
}
