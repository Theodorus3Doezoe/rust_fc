use core::sync::atomic::Ordering;

use embedded_hal::digital::InputPin;

use crate::boards::SetSpiFrequency;
use embassy_time::{Duration, Timer, with_timeout};
use embedded_hal_async::digital::Wait;
use embedded_hal_async::spi::SpiDevice;

use super::{Imu, ImuError};
use crate::types::{ImuBurst, Rates, Vec3};

const SPI_FREQ_HZ: u32 = 10_000_000;

// Registers
const INT1_CTRL: u8 = 0x0D;
const WHO_AM_I: u8 = 0x0F;
const CTRL1_XL: u8 = 0x10;
const CTRL2_G: u8 = 0x11;
const CTRL3_C: u8 = 0x12;
const CTRL4_C: u8 = 0x13;
const CTRL7_G: u8 = 0x16;
const CTRL8_XL: u8 = 0x17;
const OUTX_L_G: u8 = 0x22;

const READ_BIT: u8 = 0x80;
const EXPECTED_WHO_AM_I: u8 = 0x6C;

const GYRO_DPS_PER_LSB: f32 = 0.070; // 70 mdps / LSB
const GYRO_TO_RAD: f32 = GYRO_DPS_PER_LSB * core::f32::consts::PI / 180.0;
const ACCEL_G_PER_LSB: f32 = 0.000488;
const ACCEL_TO_MS2: f32 = ACCEL_G_PER_LSB * 9.80665;

const TAP_CFG: u8 = 0x58;
const STATUS_REG: u8 = 0x1E;

#[derive(Debug, defmt::Format)]
pub enum Lsm6dsoxError<E> {
    Spi(E),
    InvalidWhoAmI(u8),
}
pub struct Lsm6dsox<SPI, INT> {
    spi: SPI,
    int1: INT,
}

impl<SPI, INT> Lsm6dsox<SPI, INT>
where
    SPI: SpiDevice + SetSpiFrequency,
    INT: InputPin,
{
    pub async fn new(spi: SPI, int1: INT) -> Result<Self, Lsm6dsoxError<SPI::Error>> {
        let mut this = Self { spi, int1 };

        this.spi.set_frequency(SPI_FREQ_HZ);
        this.init_registers().await?;

        Ok(this)
    }

    async fn init_registers(&mut self) -> Result<(), Lsm6dsoxError<SPI::Error>> {
        // 1. Software reset
        self.spi
            .write(&[CTRL3_C, 0x01])
            .await
            .map_err(Lsm6dsoxError::Spi)?;
        Timer::after_millis(10).await;

        // 2. Controleer WHO_AM_I (0x6C)
        let mut who_buf = [WHO_AM_I | READ_BIT, 0x00];
        self.spi
            .transfer_in_place(&mut who_buf)
            .await
            .map_err(Lsm6dsoxError::Spi)?;
        if who_buf[1] != EXPECTED_WHO_AM_I {
            return Err(Lsm6dsoxError::InvalidWhoAmI(who_buf[1]));
        }

        // 3. BDU = 1 (bit 6), IF_INC = 1 (bit 2, auto-increment voor burst-read)
        self.spi
            .write(&[CTRL3_C, 0x44])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 4. I2C_disable = 1 (bit 2), LPF1_SEL_G = 0 (gyro digitale LPF1 UIT)
        self.spi
            .write(&[CTRL4_C, 0x04])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 5. Gyro High-Performance AAN, HP_EN_G = 0 (gyro HPF UIT)
        self.spi
            .write(&[CTRL7_G, 0x00])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 6. Accel HPF/slope filter UIT
        self.spi
            .write(&[CTRL8_XL, 0x00])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 7. Accel: 6.66 kHz | ±16g | LPF2_XL_EN = 0 (UIT)
        self.spi
            .write(&[CTRL1_XL, 0xA4])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 8. Gyro: 6.66 kHz | ±2000 dps
        self.spi
            .write(&[CTRL2_G, 0xAC])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // tap cfg
        let mut tap = [TAP_CFG | READ_BIT, 0x00];

        self.spi
            .transfer_in_place(&mut tap)
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        let value = tap[1] | 0x01;
        self.spi
            .write(&[TAP_CFG, value])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        let mut check = [TAP_CFG | READ_BIT, 0x00];
        self.spi
            .transfer_in_place(&mut check)
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        let readback = check[1];

        let lir_enabled = (readback & 0x01) != 0;

        defmt::info!("TAP_CFG readback={} lir={}", readback, lir_enabled);

        // 9. INT1 alleen op Gyro Data Ready (bit 1). Latched via TAP_CFG,
        //    zodat INT1 hoog blijft tot STATUS_REG gelezen wordt.
        self.spi
            .write(&[INT1_CTRL, 0x02])
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        // 10. STATUS_REG lezen om een eventueel hangende latch te clearen.
        let mut status = [STATUS_REG | READ_BIT, 0x00];
        self.spi
            .transfer_in_place(&mut status)
            .await
            .map_err(Lsm6dsoxError::Spi)?;

        Ok(())
    }
}

impl<SPI, INT> Imu<SPI> for Lsm6dsox<SPI, INT>
where
    SPI: SpiDevice + SetSpiFrequency,
    INT: InputPin + Wait,
{
    const SAMPLE_RATE_HZ: u16 = 6_667;

    async fn read_gyro(&mut self) -> Result<Rates, ImuError<SPI::Error>> {
        Ok(self.read_burst().await?.gyro)
    }

    async fn read_accel(&mut self) -> Result<Vec3, ImuError<SPI::Error>> {
        Ok(self.read_burst().await?.accel)
    }

    async fn read_burst(&mut self) -> Result<ImuBurst, ImuError<SPI::Error>> {
        if self.int1.is_high().unwrap_or(false) {
            crate::sync::IMU_LATE_READS.fetch_add(1, Ordering::Relaxed);
        } else if with_timeout(Duration::from_micros(500), self.int1.wait_for_high())
            .await
            .is_err()
        {
            return Err(ImuError::Timeout);
        }

        let mut status = [STATUS_REG | READ_BIT, 0x00];
        self.spi
            .transfer_in_place(&mut status)
            .await
            .map_err(ImuError::Spi)?;

        let mut buf = [0u8; 13];
        buf[0] = OUTX_L_G | READ_BIT;
        self.spi
            .transfer_in_place(&mut buf)
            .await
            .map_err(ImuError::Spi)?;

        Ok(ImuBurst {
            gyro: Rates {
                roll: i16::from_le_bytes([buf[1], buf[2]]) as f32 * GYRO_TO_RAD,
                pitch: i16::from_le_bytes([buf[3], buf[4]]) as f32 * GYRO_TO_RAD,
                yaw: i16::from_le_bytes([buf[5], buf[6]]) as f32 * GYRO_TO_RAD,
            },
            accel: Vec3 {
                x: i16::from_le_bytes([buf[7], buf[8]]) as f32 * ACCEL_TO_MS2,
                y: i16::from_le_bytes([buf[9], buf[10]]) as f32 * ACCEL_TO_MS2,
                z: i16::from_le_bytes([buf[11], buf[12]]) as f32 * ACCEL_TO_MS2,
            },
        })
    }
}
