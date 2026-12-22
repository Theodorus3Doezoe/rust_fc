use core::sync::atomic::Ordering;
use core::time::Duration;

use cortex_m::peripheral::DWT;
use nalgebra::{UnitQuaternion, Vector3};
use uf_ahrs::{Vqf, VqfParams};

use crate::sync::{VQF_MAX_ACCEL_US, VQF_MAX_GYRO_US};
use crate::types::{ImuBurst, Vec3};

pub struct VqfFilter {
    vqf: Vqf,
    cycles_per_us: u32,
}

impl VqfFilter {
    pub fn new(dt: Duration, initial_accel: Vec3) -> Self {
        let params = VqfParams {
            rest_threshold_gyro: 2.0_f32.to_radians(),
            #[cfg(feature = "vqf-no-bias")]
            do_bias_estimation: false,
            #[cfg(feature = "vqf-no-bias")]
            do_rest_bias_estimation: false,
            ..VqfParams::default()
        };

        let accel = Vector3::new(initial_accel.x, initial_accel.y, initial_accel.z);
        let initial_orientation = if accel.norm() > f32::EPSILON {
            let dir = accel.normalize();
            match UnitQuaternion::rotation_between(&dir, &Vector3::z()) {
                Some(q) => q,
                // Precies tegengesteld (board waterpas ondersteboven): 180°
                // om X, zodat VQF niet ten onrechte "level" denkt.
                None => UnitQuaternion::from_axis_angle(
                    &Vector3::x_axis(),
                    core::f32::consts::PI,
                ),
            }
        } else {
            UnitQuaternion::identity()
        };

        let vqf = Vqf::new_with_orientation(dt, params, initial_orientation);
        Self {
            vqf,
            cycles_per_us: (embassy_rp::clocks::clk_sys_freq() / 1_000_000).max(1),
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data")]
    pub fn update(&mut self, data: ImuBurst) -> nalgebra::UnitQuaternion<f32> {
        const GRAVITY: f32 = 9.80665;

        let gyro = Vector3::new(data.gyro.roll, data.gyro.pitch, data.gyro.yaw);
        let accel = Vector3::new(data.accel.x, data.accel.y, data.accel.z);

        let t0 = DWT::cycle_count();
        self.vqf.gyroscope_update(gyro);
        let t1 = DWT::cycle_count();
        let gyro_us = t1.wrapping_sub(t0) / self.cycles_per_us;
        VQF_MAX_GYRO_US.fetch_max(gyro_us, Ordering::Relaxed);

        let accel_norm = accel.norm();
        if accel_norm > 0.9 * GRAVITY && accel_norm < 1.1 * GRAVITY {
            let t2 = DWT::cycle_count();
            self.vqf.accelerometer_update(accel);
            let t3 = DWT::cycle_count();
            let accel_us = t3.wrapping_sub(t2) / self.cycles_per_us;
            VQF_MAX_ACCEL_US.fetch_max(accel_us, Ordering::Relaxed);
        }

        self.vqf.orientation()
    }

    pub fn orientation(&self) -> nalgebra::UnitQuaternion<f32> {
        self.vqf.orientation()
    }

    pub fn is_rest(&self) -> bool {
        self.vqf.is_rest_phase()
    }
}
