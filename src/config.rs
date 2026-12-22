// pub use crate::boards::{Board, rp2350dev::Rp2350Dev};
pub use crate::boards::*;
pub use crate::frames::{Frame, tri_copter::TriCopterFrame, v_copter::VCopterFrame};
use crate::sensors::lsm6dsox::Lsm6dsox;
pub use crate::sensors::Imu;

pub type ActiveBoard = rp2350::Rp2350Dev;
pub type SelectedImuDriver<SPI, INT> = Lsm6dsox<SPI, INT>;
pub type ActiveFrame<P, M> = TriCopterFrame<P, M>;

// pub type ActiveTelemetry = usb::UsbTx;
pub enum ExcecutorPriority {
    Low,
    Medium,
    High,
}

pub const RATE_PRIO: ExcecutorPriority = ExcecutorPriority::High;

pub mod imu {
    use super::*;
    use crate::sensors::calibrated_imu::CalibratedImu;

    pub type Spi = <ActiveBoard as Board>::ImuSpi;
    pub type Int = <ActiveBoard as Board>::ImuInt;
    pub type Raw = SelectedImuDriver<Spi, Int>;
    pub type Calibrated = CalibratedImu<Raw>;

    pub const INIT_FREQ_HZ: u32 = 1_000_000;
}

pub mod frame {

    use crate::actuators::{dshot::dshot_channel::DshotChannel, provider::ActuatorProvider};

    use super::*;

    pub type ServoPin = <ActiveBoard as ActuatorProvider>::ServoPin;
    // pub type MotorPin = <ActiveBoard as ActuatorProvider>::MotorPin;
    pub type ConcreteMotor = DshotChannel<<ActiveBoard as ActuatorProvider>::Esc>;
    pub type Concrete = ActiveFrame<ServoPin, ConcreteMotor>;
}

pub mod receiver {
    use super::*;
    use crate::boards::Board;
    use crate::receiver::crsf::CrsfReceiver;

    pub type Concrete = CrsfReceiver<<ActiveBoard as Board>::CrsfRx>;
}

pub mod transmitter {
    use super::*;
    use crate::boards::Board;
    use crate::receiver::crsf::CrsfReceiver;

    pub type Concrete = <ActiveBoard as Board>::CrsfTx;
}
pub mod esc {
    use super::*;
    use crate::actuators::provider::ActuatorProvider;
    pub type Driver = <ActiveBoard as ActuatorProvider>::Esc;
}

// pub mod telemetry {
//     pub type Concrete = crate::usb::UsbTxDriver;
// }

pub const NOMINAL_IMU_RATE_HZ: u16 = <imu::Raw as Imu<imu::Spi>>::SAMPLE_RATE_HZ;
pub const TARGET_RATE_HZ: f32 = 4_000.0;
pub const TARGET_ATTITUDE_RATE_HZ: f32 = 500.0;
pub const GYRO_FILTER_CUTOFF_HZ: f32 = 80.0;

/// Tijdelijke hardcoded accel-offset uit de bootlog (board waterpas
/// ondersteboven, dus `inverted=true`). Later vervangen door flash-opslag.
pub const ACCEL_OFFSET: crate::types::Vec3 = crate::types::Vec3 {
    x: -0.15835215,
    y: 0.057748422,
    z: 0.064536095,
};

#[derive(Clone, Copy, Debug)]
pub struct RateDivider {
    pub divisor: u32,
    pub rate_hz: f32,
}

/// Kies de integer deler die het dichtst bij `target_hz` ligt en geef de
/// werkelijke frequentie terug.
pub fn nearest_rate_divider(imu_rate_hz: f32, target_hz: f32) -> RateDivider {
    let divisor = libm::roundf(imu_rate_hz / target_hz.max(1.0)).max(1.0) as u32;
    RateDivider {
        divisor,
        rate_hz: imu_rate_hz / divisor as f32,
    }
}

pub const SERVO_FREQ_HZ: u32 = 250;
pub const DSHOT_SPEED_HZ: u32 = 600_000;
pub const MOTOR_POLE_PAIRS: f32 = 7.0;
pub const MOTOR_COUNT: usize = <frame::Concrete as Frame>::MOTOR_COUNT;
pub const MOTOR_IDLE: f32 = 0.00;

pub mod pid {
    pub struct PidGains {
        pub kp: f32,
        pub ki: f32,
        pub kd: f32,
    }

    // Bench-safe: alle gains staan bewust op 0. De FC stabiliseert dan niets;
    // je kunt de gains via live tuning (disarmed) opbouwen of ze hier vóór een
    // echte vlucht aanpassen. NOOIT met 0-gains vliegen.
    pub const ROLL: PidGains = PidGains {
        kp: 0.0,
        ki: 0.0,
        kd: 0.0,
    };
    pub const PITCH: PidGains = PidGains {
        kp: 0.0,
        ki: 0.0,
        kd: 0.0,
    };
    pub const YAW: PidGains = PidGains {
        kp: 0.0,
        ki: 0.0,
        kd: 0.0,
    };
    pub const I_LIMIT: f32 = 30.0;
}
