pub mod calibrated_imu;
pub mod lsm6dsox;
pub mod sample_rate;

use embedded_hal_async::spi::SpiDevice;

use crate::types::{ImuBurst, Rates, Vec3};

pub enum ImuError<E> {
    Spi(E),
    Timeout,
}

pub trait Imu<SPI: SpiDevice> {
    const SAMPLE_RATE_HZ: u16;
    async fn read_accel(&mut self) -> Result<Vec3, ImuError<SPI::Error>>;
    async fn read_gyro(&mut self) -> Result<Rates, ImuError<SPI::Error>>;
    async fn read_burst(&mut self) -> Result<ImuBurst, ImuError<SPI::Error>>;
}
