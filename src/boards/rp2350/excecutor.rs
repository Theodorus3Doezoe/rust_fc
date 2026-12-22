use super::super::PriorityLevel;
use crate::boards::to_priority;
use crate::config::{ExcecutorPriority, RATE_PRIO};
use embassy_executor::SendSpawner;
use embassy_executor::{Executor, InterruptExecutor};
use embassy_rp::interrupt;
use embassy_rp::interrupt::SWI_IRQ_0;
use embassy_rp::interrupt::SWI_IRQ_1;
use embassy_rp::interrupt::SWI_IRQ_2;
use embassy_rp::interrupt::SWI_IRQ_3;
use embassy_rp::interrupt::{InterruptExt, Priority};

static RATE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static AUX_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static RX_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static ATTITUDE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SWI_IRQ_0() {
    unsafe { RATE_EXECUTOR.on_interrupt() }
}

/// Rate-executor op P1, gelijk aan de async-drivers/RX. Daardoor kan een
/// driver-interrupt de rate-hotpath niet meer preempten, en kan de P0
/// imu-taak niet tijdens de rate-hotpath gewekt worden.
#[interrupt]
unsafe fn SWI_IRQ_1() {
    unsafe { AUX_EXECUTOR.on_interrupt() }
}

/// Receiver-executor op P1, gedeeld met de drivers en de rate-loop.
#[interrupt]
unsafe fn SWI_IRQ_2() {
    unsafe { RX_EXECUTOR.on_interrupt() }
}

/// Attitude/VQF-executor op P3: boven de background-thread, onder de
/// rate-loop/drivers/RX (P1) en IMU (P0). De timer staat ook op P3 en kan
/// deze executor daardoor niet preempten.
#[interrupt]
unsafe fn SWI_IRQ_3() {
    unsafe { ATTITUDE_EXECUTOR.on_interrupt() }
}

pub fn create_rate_excecutor() -> SendSpawner {
    let prio = to_priority::<Priority>(RATE_PRIO);
    SWI_IRQ_0.set_priority(prio);
    RATE_EXECUTOR.start(SWI_IRQ_0)
}

pub fn create_aux_excecutor() -> SendSpawner {
    SWI_IRQ_1.set_priority(Priority::P1);
    AUX_EXECUTOR.start(SWI_IRQ_1)
}

pub fn create_rx_excecutor() -> SendSpawner {
    SWI_IRQ_2.set_priority(Priority::P1);
    RX_EXECUTOR.start(SWI_IRQ_2)
}

pub fn create_attitude_excecutor() -> SendSpawner {
    SWI_IRQ_3.set_priority(Priority::P3);
    ATTITUDE_EXECUTOR.start(SWI_IRQ_3)
}

impl PriorityLevel for embassy_rp::interrupt::Priority {
    const HIGH: Self = Priority::P0;
    const MEDIUM: Self = Priority::P1;
    const LOW: Self = Priority::P2;
}
