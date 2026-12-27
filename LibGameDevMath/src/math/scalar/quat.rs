use std::{
    f32::consts::PI,
    ops::Index,
    simd::{StdFloat, prelude::*},
};

use crate::{
    Mat4f32x32, Vec3f32x32,
    math::scalar::{quat, vec::Vec3},
};
#[derive(Debug, PartialEq, Clone, Copy)]
pub struct Quat<T> {
    w: T,
    v: Vec3<T>,
}

unsafe impl<T: bytemuck::Zeroable> bytemuck::Zeroable for Quat<T> {}
unsafe impl<T: bytemuck::Pod> bytemuck::Pod for Quat<T> {}
impl Quat<f32x32> {
    pub fn new(axis: &Vec3<f32x32>, angle: f32x32) -> Self {
        let angle = angle / f32x32::splat(360.0) * f32x32::splat(PI) * f32x32::splat(2.0);
        let vec = axis.normalize() * (angle / f32x32::splat(2.0)).sin();
        Quat {
            w: (angle / f32x32::splat(2.0)).cos(),
            v: vec,
        }
    }

    pub fn index(&self, index: u8) -> Quat<&f32> {
        Quat {
            w: self.w.index(index as usize),
            v: self.v.index(index),
        }
    }

    pub fn identity() -> Self {
        Quat {
            w: f32x32::splat(1.0),
            v: Vec3::new_one(f32x32::splat(0.0)),
        }
    }

    pub fn zero() -> Self {
        Quat {
            w: f32x32::splat(0.0),
            v: Vec3::new_one(f32x32::splat(0.0)),
        }
    }

    pub fn is_finite(&self) -> mask32x32 {
        self.w.is_finite() & self.v.is_finite()
    }

    pub fn from_scaled_axis(v: &Vec3<f32x32>) -> Self {
        let angle = v.length();
        Quat::new(v, angle)
    }

    pub fn inverse(&self) -> Self {
        Quat {
            w: self.w,
            v: -self.v,
        }
    }

    pub fn mul_quat(&self, rhs: &Self) -> Self {
        Quat {
            w: self.w * rhs.w - self.v.dot(&rhs.v),
            v: self.v * rhs.w + rhs.v * self.w + self.v.cross(&rhs.v),
        }
    }

    pub fn rotate(&self, v: &Vec3<f32x32>) -> Vec3<f32x32> {
        let v = Quat {
            v: *v,
            w: f32x32::splat(0.0),
        };
        ((*self * v) * self.inverse()).v
    }
}

impl std::ops::Mul for Quat<f32x32> {
    type Output = Quat<f32x32>;

    fn mul(self, rhs: Self) -> Self::Output {
        self.mul_quat(&rhs)
    }
}
impl std::ops::Mul<Vec3<f32x32>> for Quat<f32x32> {
    type Output = Vec3<f32x32>;

    fn mul(self, rhs: Vec3<f32x32>) -> Self::Output {
        self.rotate(&rhs)
    }
}

#[cfg(test)]
mod tests {
    type Vec3f32x32 = Vec3<f32x32>;

    use std::fmt::Debug;

    use super::*;
    #[test]
    fn rotate_0_deg() {
        let q = Quat::new(
            &Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0)),
            f32x32::splat(0.0),
        );
        assert_eq!(
            q,
            Quat {
                w: f32x32::splat(1.0),
                v: Vec3::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(0.0))
            }
        )
    }

    #[test]
    fn rotate_90_deg() {
        let q = Quat::new(
            &Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0)),
            f32x32::splat(90.0),
        );
        assert_eq!(
            q,
            Quat {
                w: f32x32::splat(0.70710677),
                v: Vec3::new(
                    f32x32::splat(0.70710677),
                    f32x32::splat(0.0),
                    f32x32::splat(0.0)
                )
            }
        )
    }
    #[test]
    fn rotate_180_deg() {
        let q = Quat::new(
            &Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0)),
            f32x32::splat(180.0),
        );
        assert_eq!(
            q,
            Quat {
                w: f32x32::splat(-4.371139e-8),
                v: Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0))
            }
        )
    }

    #[test]
    fn rotate_vec() {
        let q_y = Quat::new(
            &Vec3::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
            f32x32::splat(90.0),
        );
        let q_x = Quat::new(
            &Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0)),
            f32x32::splat(45.0),
        );
        let q3 = q_x * q_y;

        let vec = &Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0));

        eprintln!(
            "q1: {q_y:?},\n q2: {q_x:?},\n q3: {q3:?},\n rotating vec with q3 {:?}",
            q3.rotate(vec)
        );

        assert_eq!(
            q_y * *vec,
            Vec3::new(
                f32x32::splat(0.0),
                f32x32::splat(0.0),
                f32x32::splat(-0.99999994)
            )
        );
        assert_eq!(
            q_x * q_y * *vec,
            Vec3::new(
                f32x32::splat(0.0),
                f32x32::splat(0.70710677),
                f32x32::splat(-0.7071067)
            )
        );

        assert_eq!(
            q3 * *vec,
            Vec3::new(
                f32x32::splat(0.0),
                f32x32::splat(0.70710677),
                f32x32::splat(-0.7071067)
            )
        );
        //     q,
        //     Quat {
        //         w: f32x32::splat(-4.371139e-8),
        //         v: Vec3::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0))
        //     }
        // )
    }
}
