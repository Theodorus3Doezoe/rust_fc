use super::{Imu, ImuBurst, ImuError};
use embedded_hal_async::spi::SpiDevice;

use crate::types::{Rates, Vec3};

pub struct CalibratedImu<I> {
    inner_imu: I,
    gyro_offset: Vec3,
    accel_offset: Vec3,
    initial_accel: Vec3,
}

impl<I> CalibratedImu<I> {
    pub fn new(inner_imu: I) -> Self {
        Self {
            inner_imu,
            gyro_offset: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            accel_offset: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            initial_accel: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 9.80665,
            },
        }
    }

    pub async fn calibrate<SPI: SpiDevice>(&mut self) -> Result<(), ImuError<SPI::Error>>
    where
        I: Imu<SPI>,
    {
        defmt::info!("Calibrating imu keep device still");
        embassy_time::Timer::after_millis(100).await;

        let mut sum_x = 0.0;
        let mut sum_y = 0.0;
        let mut sum_z = 0.0;
        let mut acc_x = 0.0;
        let mut acc_y = 0.0;
        let mut acc_z = 0.0;

        const SAMPLES: usize = 1000;

        for _ in 0..SAMPLES {
            let burst = self.inner_imu.read_burst().await?;

            sum_x += burst.gyro.roll;
            sum_y += burst.gyro.pitch;
            sum_z += burst.gyro.yaw;

            acc_x += burst.accel.x;
            acc_y += burst.accel.y;
            acc_z += burst.accel.z;

            embassy_time::Timer::after_micros(1000).await;
        }

        self.gyro_offset = Vec3 {
            x: sum_x / SAMPLES as f32,
            y: sum_y / SAMPLES as f32,
            z: sum_z / SAMPLES as f32,
        };
        self.initial_accel = Vec3 {
            x: acc_x / SAMPLES as f32,
            y: acc_y / SAMPLES as f32,
            z: acc_z / SAMPLES as f32,
        };

        defmt::info!("Calibration sucessfull: {}", self.gyro_offset);
        Ok(())
    }

    pub fn raw_initial_accel(&self) -> Vec3 {
        self.initial_accel
    }

    /// Gemiddelde accel bij boot, gecorrigeerd met de eventuele accel-offset.
    pub fn initial_accel(&self) -> Vec3 {
        Vec3 {
            x: self.initial_accel.x - self.accel_offset.x,
            y: self.initial_accel.y - self.accel_offset.y,
            z: self.initial_accel.z - self.accel_offset.z,
        }
    }

    pub fn set_accel_offset(&mut self, offset: Vec3) {
        self.accel_offset = offset;
    }

    pub fn accel_offset(&self) -> Vec3 {
        self.accel_offset
    }
}

impl<I, SPI> Imu<SPI> for CalibratedImu<I>
where
    I: Imu<SPI>,
    SPI: SpiDevice,
{
    const SAMPLE_RATE_HZ: u16 = I::SAMPLE_RATE_HZ;
    async fn read_accel(&mut self) -> Result<Vec3, ImuError<SPI::Error>> {
        let accel = self.inner_imu.read_accel().await?;
        Ok(Vec3 {
            x: accel.x - self.accel_offset.x,
            y: accel.y - self.accel_offset.y,
            z: accel.z - self.accel_offset.z,
        })
    }

    async fn read_gyro(&mut self) -> Result<Rates, ImuError<SPI::Error>> {
        let raw = self.inner_imu.read_gyro().await?;
        Ok(Rates {
            roll: raw.roll - self.gyro_offset.x,
            pitch: raw.pitch - self.gyro_offset.y,
            yaw: raw.yaw - self.gyro_offset.z,
        })
    }

    async fn read_burst(&mut self) -> Result<ImuBurst, ImuError<SPI::Error>> {
        let mut burst = self.inner_imu.read_burst().await?;
        burst.gyro.roll -= self.gyro_offset.x;
        burst.gyro.pitch -= self.gyro_offset.y;
        burst.gyro.yaw -= self.gyro_offset.z;
        burst.accel.x -= self.accel_offset.x;
        burst.accel.y -= self.accel_offset.y;
        burst.accel.z -= self.accel_offset.z;
        Ok(burst)
    }
}
