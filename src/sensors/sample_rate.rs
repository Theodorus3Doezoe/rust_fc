use super::{Imu, ImuError};
use embassy_time::{self, Instant};
use embedded_hal_async::spi::SpiDevice;

pub async fn measure_sample_rate_hz<SPI, I>(
    imu: &mut I,
    samples: u32,
) -> Result<f32, ImuError<SPI::Error>>
where
    SPI: SpiDevice,
    I: Imu<SPI>,
{
    imu.read_burst().await?;

    let start = Instant::now();
    for _ in 0..samples {
        let _ = imu.read_burst().await?;
    }

    let elapsed_us = start.elapsed().as_micros();
    let odr = samples as f32 / (elapsed_us as f32 / 1_000_000.0);
    defmt::info!("IMU measured ODR: {} Hz", odr);
    Ok(odr)
}
