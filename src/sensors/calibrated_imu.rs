use super::{Imu, ImuBurst, ImuError};
use embedded_hal_async::spi::SpiDevice;

use crate::types::{Rates, Vec3};

const CALIBRATION_SAMPLES: usize = 2000;
const CALIBRATION_SAMPLE_PERIOD_US: u64 = 1000;
const GYRO_STD_MAX_RAD_S: f32 = 0.02;
const ACCEL_STD_MAX_MS2: f32 = 0.15;

#[derive(Clone, Copy)]
struct ChannelStats {
    mean: f32,
    m2: f32,
    n: u32,
}

impl ChannelStats {
    const fn new() -> Self {
        Self {
            mean: 0.0,
            m2: 0.0,
            n: 0,
        }
    }

    /// Welford-update: stabiele online variantie zonder alle samples op te slaan.
    fn add(&mut self, x: f32) {
        self.n += 1;
        let n = self.n as f32;
        let delta = x - self.mean;
        self.mean += delta / n;
        self.m2 += delta * (x - self.mean);
    }

    fn std_dev(&self) -> f32 {
        if self.n > 1 {
            libm::sqrtf(self.m2 / (self.n as f32 - 1.0))
        } else {
            0.0
        }
    }
}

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
        let mut attempt: u32 = 1;

        loop {
            defmt::info!("Calibrating imu keep device still (attempt {})", attempt);
            embassy_time::Timer::after_millis(100).await;

            let mut gyro = [ChannelStats::new(); 3];
            let mut accel = [ChannelStats::new(); 3];

            for _ in 0..CALIBRATION_SAMPLES {
                let burst = self.inner_imu.read_burst().await?;

                gyro[0].add(burst.gyro.roll);
                gyro[1].add(burst.gyro.pitch);
                gyro[2].add(burst.gyro.yaw);
                accel[0].add(burst.accel.x);
                accel[1].add(burst.accel.y);
                accel[2].add(burst.accel.z);

                embassy_time::Timer::after_micros(CALIBRATION_SAMPLE_PERIOD_US).await;
            }

            let gyro_std = [gyro[0].std_dev(), gyro[1].std_dev(), gyro[2].std_dev()];
            let accel_std = [
                accel[0].std_dev(),
                accel[1].std_dev(),
                accel[2].std_dev(),
            ];
            defmt::info!(
                "Calibration std: gyro=({},{},{}) rad/s accel=({},{},{}) m/s2",
                gyro_std[0],
                gyro_std[1],
                gyro_std[2],
                accel_std[0],
                accel_std[1],
                accel_std[2]
            );

            let still = gyro_std.iter().all(|v| *v <= GYRO_STD_MAX_RAD_S)
                && accel_std.iter().all(|v| *v <= ACCEL_STD_MAX_MS2);

            if !still {
                defmt::warn!(
                    "Calibration rejected: motion detected (attempt {}), retrying",
                    attempt
                );
                attempt += 1;
                continue;
            }

            self.gyro_offset = Vec3 {
                x: gyro[0].mean,
                y: gyro[1].mean,
                z: gyro[2].mean,
            };
            self.initial_accel = Vec3 {
                x: accel[0].mean,
                y: accel[1].mean,
                z: accel[2].mean,
            };

            defmt::info!(
                "Calibration sucessfull: gyro=({},{},{}) accel_raw=({},{},{})",
                self.gyro_offset.x,
                self.gyro_offset.y,
                self.gyro_offset.z,
                self.initial_accel.x,
                self.initial_accel.y,
                self.initial_accel.z
            );
            return Ok(());
        }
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
