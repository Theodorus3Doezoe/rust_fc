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

use heapless::spsc::Queue;
use static_cell::StaticCell;

use crate::{
    state::{SYSTEM, State},
    sync::{AtomicF32, AtomicRates, ImuQueue, SignaledQueue},
    tasks::{
        attitude::attitude_task, esc_telemetry::esc_task, imu::imu_task,
        notch_worker::notch_worker_task, rate::rate_task, rpm_worker::rpm_worker_task,
        rx::receiver_task, safety_task::safety,
    },
};

static IMU_QUEUE: StaticCell<ImuQueue> = StaticCell::new();
static ESC_QUEUE: StaticCell<SignaledQueue<(usize, u64), 16>> = StaticCell::new();
static THROTTLE: AtomicF32 = AtomicF32::new(0.0);
static PILOT_INPUT: AtomicRates = AtomicRates::new();
static RATE_SETPOINTS: AtomicRates = AtomicRates::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let platform = platform::Platform::init().await;
    SYSTEM.set_state(State::Disarmed);

    let queue = IMU_QUEUE.init(Queue::new());
    let (imu_producer, imu_consumer) = queue.split();
    let esc_queue = ESC_QUEUE.init(SignaledQueue::new());
    let (esc_telem_tx, esc_telem_rx) = esc_queue.split();

    let attitude_rate_hz = platform.attitude_rate_hz;
    let initial_accel = platform.initial_accel;

    spawner.spawn(safety().unwrap());
    spawner.spawn(esc_task(esc_telem_rx).unwrap());
    platform.rate_spawner.spawn(
        imu_task(
            platform.imu,
            platform.imu_rate_hz,
            imu_producer,
            platform.control_divisor,
        )
        .unwrap(),
    );
    platform
        .rx_spawner
        .spawn(receiver_task(platform.rx, &THROTTLE, &PILOT_INPUT).unwrap());
    // Rate-loop op P1, gelijk met de drivers/RX. De P0 imu-taak blijft hoger,
    // maar kan de rate-hotpath niet onderbreken omdat zijn DMA/GPIO-wake op
    // P1 wacht tot de rate-taak klaar is. De timer staat op P3.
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
    // Attitude/VQF op P3: boven de background-thread, onder rate/drivers/RX
    // (P1) en IMU (P0).
    platform.attitude_spawner.spawn(
        attitude_task(
            imu_consumer,
            &PILOT_INPUT,
            &RATE_SETPOINTS,
            attitude_rate_hz,
            initial_accel,
        )
        .unwrap(),
    );
    spawner.spawn(notch_worker_task().unwrap());
    spawner.spawn(rpm_worker_task().unwrap());
}
