use embassy_executor::SendSpawner;

// use crate::config::{Board, BoardType, frame, imu};
use crate::config::{ActiveBoard, frame, receiver};
use crate::sensors::sample_rate;
use crate::tasks::usb;
use crate::{
    config::*,
    state::{ArmBlockFlags, SYSTEM},
};
// use crate::config::{Board, BoardType, ConcreteImu, RawImu};

pub struct Platform {
    pub board: ActiveBoard, // can be dropped
    pub imu: imu::Calibrated,
    pub frame: frame::Concrete,
    pub usb_dev: usb::UsbDev,
    pub rx: receiver::Concrete,
    pub crsf_tx: <ActiveBoard as Board>::CrsfTx,
    pub rate_spawner: SendSpawner,
    pub aux_spawner: SendSpawner,
    pub rx_spawner: SendSpawner,
    pub attitude_spawner: SendSpawner,
    pub imu_rate_hz: f32,
    pub control_divisor: u32,
    pub control_rate_hz: f32,
    pub attitude_rate_hz: f32,
    pub initial_accel: crate::types::Vec3,
}

impl Platform {
    pub async fn init() -> Self {
        let mut board = ActiveBoard::init();

        // Enable the Cortex-M DWT cycle counter for low-overhead timing diagnostics.
        // SAFETY: single-core firmware; cortex-m peripherals are only stolen for debug setup.
        unsafe {
            let mut core = cortex_m::Peripherals::steal();
            core.DCB.enable_trace();
            cortex_m::peripheral::DWT::unlock();
            core.DWT.enable_cycle_counter();
        }

        let (imu_spi, imu_int) = board.take_imu();

        let mut raw_imu = imu::Raw::new(imu_spi, imu_int)
            .await
            .expect("Error: IMU failed to initialize");

        let nominal = crate::config::NOMINAL_IMU_RATE_HZ as f32;
        let imu_rate_hz = match sample_rate::measure_sample_rate_hz(&mut raw_imu, 1000).await {
            Ok(hz) if hz >= nominal * 0.5 && hz <= nominal * 1.5 => hz,
            Ok(hz) => {
                defmt::warn!("Imu rate outside of range: {}", hz);
                nominal
            }
            Err(_) => {
                defmt::warn!("Imu rate measurement failed, fallback to nominal value");
                nominal
            }
        };

        let control = nearest_rate_divider(imu_rate_hz, TARGET_RATE_HZ);
        let attitude = nearest_rate_divider(imu_rate_hz, TARGET_ATTITUDE_RATE_HZ);
        let control_divisor = control.divisor;
        let control_rate_hz = control.rate_hz;
        let attitude_rate_hz = attitude.rate_hz;
        defmt::info!(
            "IMU control rate: {} Hz (divisor {})",
            control_rate_hz,
            control_divisor
        );
        defmt::info!(
            "IMU attitude rate: {} Hz (divisor {})",
            attitude_rate_hz,
            attitude.divisor
        );

        let mut imu = imu::Calibrated::new(raw_imu);
        SYSTEM.add_arm_error(ArmBlockFlags::CALIBRATING);
        match imu.calibrate().await {
            Ok(()) => {
                SYSTEM.clear_arm_error(ArmBlockFlags::CALIBRATING);
            }
            Err(_) => {
                defmt::warn!("IMU calibration failed (sensor read error), keep drone steady");
            }
        }

        #[cfg(not(feature = "accel-cal"))]
        imu.set_accel_offset(crate::config::ACCEL_OFFSET);

        #[cfg(feature = "accel-cal")]
        {
            // Alleen gebruiken met de drone stil op een waterpas oppervlak.
            // Ook waterpas ondersteboven mag: dan is de verwachte z-waarde -g.
            const GRAVITY: f32 = 9.80665;
            let raw = imu.raw_initial_accel();
            let inverted = raw.z < 0.0;
            let expected_z = if inverted { -GRAVITY } else { GRAVITY };
            let offset = crate::types::Vec3 {
                x: raw.x,
                y: raw.y,
                z: raw.z - expected_z,
            };
            imu.set_accel_offset(offset);
            defmt::info!(
                "ACCEL cal inverted={} raw=({},{},{}) offset=({},{},{})",
                inverted,
                raw.x,
                raw.y,
                raw.z,
                offset.x,
                offset.y,
                offset.z
            );
        }
        let initial_accel = imu.initial_accel();

        // give frame init board actuator as provider to frame

        let mut frame = frame::Concrete::init(&mut board);
        // Zet de motordraairichting via DShot 7/8 en sla die op met 12.
        // De ESCs moeten hiervoor gevoed zijn: doe de 3S aan vóór (of
        // tegelijk met) de Pico, anders missen ze de commando's bij de
        // eerste boot. Daarna staat de richting in de ESC-EEPROM.
        frame.set_direction(true).await;
        // make the channels more seperated and dynamic
        // add generic servo driver for pwm_channels
        //
        let usb_driver = board.take_usb_driver();

        let usb_dev = usb::UsbManager::init(usb_driver);

        let (crsf_tx, crsf_rx) = board.take_crsf_uart();
        let rx = crate::receiver::crsf::CrsfReceiver::new(crsf_rx);
        // let tx = telemetry::Concrete::init();

        let rate_spawner = ActiveBoard::start_rate_executor();
        let aux_spawner = ActiveBoard::start_aux_executor();
        let rx_spawner = ActiveBoard::start_rx_executor();
        let attitude_spawner = ActiveBoard::start_attitude_executor();

        Self {
            board,
            imu,
            frame,
            usb_dev,
            rx,
            crsf_tx,
            rate_spawner,
            aux_spawner,
            rx_spawner,
            attitude_spawner,
            imu_rate_hz,
            control_divisor,
            control_rate_hz,
            attitude_rate_hz,
            initial_accel,
        }
    }
}
