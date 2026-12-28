use std::{
    fmt::{Debug, Display},
    ops::Index,
    simd::StdFloat,
};

use crate::math::scalar::vec::Vec3;
use std::simd::prelude::*;
#[derive(Debug, Clone, Copy)]
pub struct EAngle<T> {
    pitch: T,
    yaw: T,
    roll: T,
}

unsafe impl<T: bytemuck::Zeroable> bytemuck::Zeroable for EAngle<T> {}
unsafe impl<T: bytemuck::Pod> bytemuck::Pod for EAngle<T> {}
impl EAngle<f32x32> {
    pub fn new(pitch: f32x32, yaw: f32x32, roll: f32x32) -> Self {
        let pitch = pitch.simd_gt(f32x32::splat(89.0)).select(
            f32x32::splat(89.0f32),
            pitch
                .simd_lt(f32x32::splat(-89.0))
                .select(f32x32::splat(-89.0f32), pitch),
        );
        let mut yaw = (yaw % f32x32::splat(360.0) + f32x32::splat(360.0)) % f32x32::splat(360.0);

        yaw = yaw
            .simd_gt(f32x32::splat(180.0))
            .select(yaw - f32x32::splat(360.0), yaw);

        EAngle { pitch, yaw, roll }
    }
    pub fn index(&self, index: u8) -> EAngle<&f32> {
        EAngle {
            pitch: self.pitch.index(index as usize),
            yaw: self.yaw.index(index as usize),
            roll: self.roll.index(index as usize),
        }
    }
    pub fn set_p(&mut self, pitch: f32x32) {
        self.pitch = pitch.simd_gt(f32x32::splat(89.0)).select(
            f32x32::splat(89.0f32),
            pitch
                .simd_lt(f32x32::splat(-89.0))
                .select(f32x32::splat(-89.0f32), pitch),
        );
    }
    pub fn set_y(&mut self, yaw: f32x32) {
        let mut yaw = ((yaw % f32x32::splat(360.0)) + f32x32::splat(360.0)) % f32x32::splat(360.0);

        yaw = yaw
            .simd_gt(f32x32::splat(180.0))
            .select(yaw - f32x32::splat(360.0), yaw);

        self.yaw = yaw;
    }
    pub fn set_r(&mut self, roll: f32x32) {
        self.roll = roll;
    }

    pub fn get_p(&self) -> f32x32 {
        self.pitch
    }
    pub fn get_y(&self) -> f32x32 {
        self.yaw
    }
    pub fn get_r(&self) -> f32x32 {
        self.roll
    }

    pub fn to_vec3(&self) -> Vec3<f32x32> {
        let deg_to_rad = f32x32::splat(std::f32::consts::PI / 180.0);
        let pitch = self.pitch * deg_to_rad;
        let yaw = self.yaw * deg_to_rad;

        Vec3::new(
            yaw.cos() * pitch.cos(),
            pitch.sin(),
            yaw.sin() * pitch.cos(),
        )
    }
}
#[cfg(test)]
mod tests {
    use std::fmt::Debug;

    use super::*;

    #[test]
    fn set_p() {
        let mut eangle = EAngle::new(
            f32x32::splat(0.0f32),
            f32x32::splat(0.0),
            f32x32::splat(0.0),
        );
        eangle.set_p(f32x32::splat(45.0));
        assert_eq!(eangle.get_p(), f32x32::splat(45.0));
        eangle.set_p(f32x32::splat(90.0));
        assert_eq!(eangle.get_p(), f32x32::splat(89.0));
        eangle.set_p(-f32x32::splat(45.0));
        assert_eq!(eangle.get_p(), -f32x32::splat(45.0));
        eangle.set_p(-f32x32::splat(90.0));
        assert_eq!(eangle.get_p(), -f32x32::splat(89.0));
    }

    #[test]
    fn set_y() {
        let mut eangle = EAngle::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(0.0));
        eangle.set_y(f32x32::splat(45.0));
        assert_eq!(eangle.get_y(), f32x32::splat(45.0));
        eangle.set_y(f32x32::splat(3566.0));
        assert_eq!(eangle.get_y(), -f32x32::splat(34.0));
        eangle.set_y(-f32x32::splat(45.0));
        assert_eq!(eangle.get_y(), -f32x32::splat(45.0));
        eangle.set_y(-f32x32::splat(3566.0));
        assert_eq!(eangle.get_y(), f32x32::splat(34.0));

        fn set_y_check(eangle: &mut EAngle<f32x32>, yaw: f32x32) {
            let mut yaw = yaw;
            while yaw < (-f32x32::splat(180.0)) {
                yaw = yaw + f32x32::splat(360.0);
            }
            while yaw > (f32x32::splat(180.0)) {
                yaw = yaw - f32x32::splat(360.0);
            }
            eangle.yaw = yaw;
        }
        let yaw_angles = [
            f32x32::splat(32.0f32),
            f32x32::splat(77466374.0),
            f32x32::splat(555.0),
            f32x32::splat(360.0),
            f32x32::splat(180.0),
            f32x32::splat(181.0),
            -f32x32::splat(181.0),
            -f32x32::splat(360.0),
            f32x32::splat(361.0),
            -f32x32::splat(361.0),
            f32x32::splat(77564754.0),
            -f32x32::splat(9958857.0),
        ];

        let mut check = EAngle::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(0.0));

        for angle in yaw_angles {
            eangle.set_y(angle);
            set_y_check(&mut check, angle);
            eprintln!("{angle:?}");
            assert_eq!(eangle.get_y(), check.get_y());
        }
    }
}
