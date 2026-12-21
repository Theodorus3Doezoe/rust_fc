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
    sync::{AtomicF32, AtomicRates, ImuQueue, SignaledQueue},
    tasks::{
        attitude::attitude_task, esc_telemetry::esc_task, imu::imu_task, rate::rate_task,
        rx::receiver_task, safety_task::safety, tx::tx_telemetry_task, usb::usb_task,
    },
};

use heapless::spsc::Queue;
use static_cell::StaticCell;

static IMU_QUEUE: StaticCell<ImuQueue> = StaticCell::new();
static PILOT_INPUT: AtomicRates = AtomicRates::new();
static THROTTLE: AtomicF32 = AtomicF32::new(0.0);
static RATE_SETPOINTS: AtomicRates = AtomicRates::new();
static ESC_QUEUE: StaticCell<SignaledQueue<(usize, u64), 16>> = StaticCell::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut platform = platform::Platform::init().await;
    SYSTEM.set_state(State::Disarmed);
    let queue = IMU_QUEUE.init(Queue::new());
    let (producer, consumer) = queue.split();

    let esc_telem_queue = ESC_QUEUE.init(SignaledQueue::new());
    let (esc_telem_tx, esc_telem_rx) = esc_telem_queue.split();

    spawner.spawn(esc_task(esc_telem_rx).unwrap());
    // Notch worker is currently disabled: dynamic notch updates stay parked.
    // spawner.spawn(notch_worker_task().unwrap());

    // Receiver op de P1-executor: die mag nooit verhongeren, ook niet als de
    // attitude-taak op P2 of de rate-loop op P0 druk bezig is.
    spawner.spawn(tx_telemetry_task(platform.crsf_tx).unwrap());
    spawner.spawn(usb_task(platform.usb_dev).unwrap());
    spawner.spawn(safety().unwrap());
    platform.rate_spawner.spawn(
        imu_task(
            platform.imu,
            platform.imu_rate_hz,
            producer,
            platform.control_divisor,
        )
        .unwrap(),
    );
    platform
        .rx_spawner
        .spawn(receiver_task(platform.rx, &THROTTLE, &PILOT_INPUT).unwrap());
    platform.aux_spawner.spawn(
        rate_task(
            platform.frame,
            &RATE_SETPOINTS,
            &THROTTLE,
            esc_telem_tx,
            platform.control_rate_hz,
        )
        .unwrap(),
    );
    platform
        .aux_spawner
        .spawn(attitude_task(consumer, &PILOT_INPUT, &RATE_SETPOINTS).unwrap());

    // SYSTEM.set_state(State::Disarmed);
}
