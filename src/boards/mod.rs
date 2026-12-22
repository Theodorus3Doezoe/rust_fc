use crate::actuators::provider::ActuatorProvider;
use embassy_executor::SendSpawner;
use embassy_usb_driver::Driver;
use embedded_hal::digital::InputPin;
use embedded_hal_async::spi::SpiDevice;

pub mod rp2350;

pub trait UartRead {
    type Error: defmt::Format + core::fmt::Debug;
    async fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), Self::Error>;
}

pub trait UartWrite {
    type Error: defmt::Format + core::fmt::Debug;
    async fn write_all(&mut self, buf: &[u8]) -> Result<(), Self::Error>;
}

pub trait SetSpiFrequency {
    fn set_frequency(&mut self, freq_hz: u32);
}

pub trait Board: ActuatorProvider {
    type ImuSpi: SpiDevice + SetSpiFrequency;
    type ImuInt: InputPin;
    type UsbDriver: Driver<'static>;
    type CrsfTx: UartWrite;
    type CrsfRx: UartRead;

    fn init() -> Self;
    fn take_imu(&mut self) -> (Self::ImuSpi, Self::ImuInt);
    fn take_usb_driver(&mut self) -> Self::UsbDriver;
    fn take_crsf_uart(&mut self) -> (Self::CrsfTx, Self::CrsfRx);
    fn start_rate_executor() -> SendSpawner;
    /// Executor voor tijdkritische support-taken (receiver/attitude), onder de
    /// rate-loop maar boven de thread-executor.
    fn start_aux_executor() -> SendSpawner;
    /// Executor op P1 speciaal voor de receiver: die mag nooit verhongeren.
    fn start_rx_executor() -> SendSpawner;
    /// Executor voor attitude/VQF op P3: boven background, onder flight control.
    fn start_attitude_executor() -> SendSpawner;
}

use crate::config::ExcecutorPriority;

pub trait PriorityLevel: Copy {
    const HIGH: Self;
    const MEDIUM: Self;
    const LOW: Self;
}

pub fn to_priority<P: PriorityLevel>(logical: ExcecutorPriority) -> P {
    match logical {
        ExcecutorPriority::High => P::HIGH,
        ExcecutorPriority::Medium => P::MEDIUM,
        ExcecutorPriority::Low => P::LOW,
    }
}
