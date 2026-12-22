use crate::controllers::pid_controller::{PidConfig, PidController};
use crate::sync::PidTune;
use crate::types::Rates;

pub struct RatePID {
    roll: PidController,
    pitch: PidController,
    yaw: PidController,
}

impl RatePID {
    // clean it later to a single config
    pub fn new(roll: PidConfig, pitch: PidConfig, yaw: PidConfig) -> Result<Self, &'static str> {
        Ok(Self {
            roll: PidController::new(roll)?,
            pitch: PidController::new(pitch)?,
            yaw: PidController::new(yaw)?,
        })
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn update(
        &mut self,
        setpoints: Rates,
        gyro: Rates,
        dt: f32,
        throttle: f32,
    ) -> Rates {
        Rates {
            roll: self.roll.update(setpoints.roll, gyro.roll, dt, throttle),
            pitch: self.pitch.update(setpoints.pitch, gyro.pitch, dt, throttle),
            yaw: self.yaw.update(setpoints.yaw, gyro.yaw, dt, throttle),
        }
    }

    pub fn reset(&mut self) {
        self.roll.reset();
        self.pitch.reset();
        self.yaw.reset();
    }

    pub fn set_ki(&mut self, ki: Rates) {
        self.roll.set_ki(ki.roll);
        self.pitch.set_ki(ki.pitch);
        self.yaw.set_ki(ki.yaw);
    }

    pub fn set_kp(&mut self, kp: Rates) {
        self.roll.set_kp(kp.roll);
        self.pitch.set_kp(kp.pitch);
        self.yaw.set_kp(kp.yaw);
    }

    pub fn set_kd(&mut self, kd: Rates) {
        self.roll.set_kd(kd.roll);
        self.pitch.set_kd(kd.pitch);
        self.yaw.set_kd(kd.yaw);
    }

    pub fn set_all(&mut self, gains: [crate::sync::PidTune; 3]) {
        self.set_kp(crate::types::Rates {
            roll: gains[0].kp,
            pitch: gains[1].kp,
            yaw: gains[2].kp,
        });
        self.set_ki(crate::types::Rates {
            roll: gains[0].ki,
            pitch: gains[1].ki,
            yaw: gains[2].ki,
        });
        self.set_kd(crate::types::Rates {
            roll: gains[0].kd,
            pitch: gains[1].kd,
            yaw: gains[2].kd,
        });
    }
}
