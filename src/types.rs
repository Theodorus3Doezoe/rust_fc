use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, defmt::Format, Default)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}
#[derive(Debug, Deserialize, Serialize, Clone, Copy, defmt::Format, Default)]
pub struct Rates {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}
#[derive(Debug, Clone, Copy, defmt::Format, Default)]
pub struct ImuBurst {
    pub accel: Vec3,
    pub gyro: Rates,
}

#[derive(Debug, Clone, Copy, defmt::Format, Default)]
pub struct ControlSample {
    pub gyro: Rates,
    pub seq: u32,
}
