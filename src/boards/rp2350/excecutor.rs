use super::super::PriorityLevel;
use crate::boards::to_priority;
use crate::config::{ExcecutorPriority, RATE_PRIO};
use embassy_executor::SendSpawner;
use embassy_executor::{Executor, InterruptExecutor};
use embassy_rp::interrupt;
use embassy_rp::interrupt::SWI_IRQ_0;
use embassy_rp::interrupt::SWI_IRQ_1;
use embassy_rp::interrupt::SWI_IRQ_2;
use embassy_rp::interrupt::{InterruptExt, Priority};

static RATE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static AUX_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
static RX_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SWI_IRQ_0() {
    unsafe { RATE_EXECUTOR.on_interrupt() }
}

/// Support-executor: attitude. Draait op P2 (boven de thread-executor, onder
/// de async-drivers op P1 en de rate-loop op P0).
#[interrupt]
unsafe fn SWI_IRQ_1() {
    unsafe { AUX_EXECUTOR.on_interrupt() }
}

/// Receiver-executor op P1: de RX mag nooit verhongeren, ook niet als de
/// attitude-taak op P2 druk bezig is of de rate-loop bijna alle CPU gebruikt.
#[interrupt]
unsafe fn SWI_IRQ_2() {
    unsafe { RX_EXECUTOR.on_interrupt() }
}

pub fn create_rate_excecutor() -> SendSpawner {
    let prio = to_priority::<Priority>(RATE_PRIO);
    SWI_IRQ_0.set_priority(prio);
    RATE_EXECUTOR.start(SWI_IRQ_0)
}

pub fn create_aux_excecutor() -> SendSpawner {
    SWI_IRQ_1.set_priority(Priority::P2);
    AUX_EXECUTOR.start(SWI_IRQ_1)
}

pub fn create_rx_excecutor() -> SendSpawner {
    SWI_IRQ_2.set_priority(Priority::P1);
    RX_EXECUTOR.start(SWI_IRQ_2)
}

impl PriorityLevel for embassy_rp::interrupt::Priority {
    const HIGH: Self = Priority::P0;
    const MEDIUM: Self = Priority::P1;
    const LOW: Self = Priority::P2;
}
