use crate::math::scalar::common::tan_f32x32;
use crate::math::scalar::vec::Vec3;
use std::ops::Index;
use std::simd::prelude::*;
use std::{
    ops::{Add, Div, Mul, Sub},
    simd::StdFloat,
};
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4<T> {
    // Stored as 4 column vectors: cols[column][row]
    cols: [[T; 4]; 4],
}

unsafe impl<T: bytemuck::Zeroable> bytemuck::Zeroable for Mat4<T> {}
unsafe impl<T: bytemuck::Pod> bytemuck::Pod for Mat4<T> {}
impl Mat4<f32x32> {
    pub fn zero() -> Self {
        Mat4 {
            cols: [[f32x32::splat(0.0); 4]; 4],
        }
    }
    pub fn index(&self, index: u8) -> Mat4<f32> {
        Mat4 {
            cols: [
                [
                    *self.cols[0][0].index(index as usize),
                    *self.cols[0][1].index(index as usize),
                    *self.cols[0][2].index(index as usize),
                    *self.cols[0][3].index(index as usize),
                ], // Col 0
                [
                    *self.cols[1][0].index(index as usize),
                    *self.cols[1][1].index(index as usize),
                    *self.cols[1][2].index(index as usize),
                    *self.cols[1][3].index(index as usize),
                ], // Col 1
                [
                    *self.cols[2][0].index(index as usize),
                    *self.cols[2][1].index(index as usize),
                    *self.cols[2][2].index(index as usize),
                    *self.cols[2][3].index(index as usize),
                ], // Col 2
                [
                    *self.cols[3][0].index(index as usize),
                    *self.cols[3][1].index(index as usize),
                    *self.cols[3][2].index(index as usize),
                    *self.cols[3][3].index(index as usize),
                ], // Col 3
            ],
        }
    }
    pub fn identity() -> Self {
        let (z, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        Mat4 {
            cols: [
                [o, z, z, z], // Col 0
                [z, o, z, z], // Col 1
                [z, z, o, z], // Col 2
                [z, z, z, o], // Col 3
            ],
        }
        .transpose()
    }
    pub fn from_rows(r0: [f32x32; 4], r1: [f32x32; 4], r2: [f32x32; 4], r3: [f32x32; 4]) -> Self {
        Self {
            cols: [r0, r1, r2, r3],
        }
        .transpose()
    }

    pub fn from_cols(c0: [f32x32; 4], c1: [f32x32; 4], c2: [f32x32; 4], c3: [f32x32; 4]) -> Self {
        Self {
            cols: [c0, c1, c2, c3],
        }
    }
    pub fn from_vec3(
        r0: Vec3<f32x32>,
        r1: Vec3<f32x32>,
        r2: Vec3<f32x32>,
        r3: Vec3<f32x32>,
    ) -> Self {
        Self {
            cols: [
                [*r0.x(), *r0.y(), *r0.z(), f32x32::splat(0.0)],
                [*r1.x(), *r1.y(), *r1.z(), f32x32::splat(0.0)],
                [*r2.x(), *r2.x(), *r2.x(), f32x32::splat(0.0)],
                [*r3.x(), *r3.y(), *r3.z(), f32x32::splat(1.0)],
            ],
        }
    }

    pub fn mul_point(&self, v: Vec3<f32x32>) -> Vec3<f32x32> {
        let (x, y, z) = (v.x(), v.y(), v.z());

        let (r0, r1, r2) = (
            self.cols[0][0] * x + self.cols[1][0] * y + self.cols[2][0] * z + self.cols[3][0],
            self.cols[0][1] * x + self.cols[1][1] * y + self.cols[2][1] * z + self.cols[3][1],
            self.cols[0][2] * x + self.cols[1][2] * y + self.cols[2][2] * z + self.cols[3][2],
        );
        Vec3::new(r0, r1, r2)
    }

    pub fn mul_mat(&self, other: Self) -> Self {
        let z: f32x32 = f32x32::splat(0.0);
        let mut cols = [[z; 4]; 4];
        for c in 0..4 {
            for r in 0..4 {
                let mut sum = z;
                for k in 0..4 {
                    sum = sum + self.cols[k][r] * other.cols[c][k];
                }
                cols[c][r] = sum;
            }
        }
        Self { cols }
    }

    pub fn translation(x: f32x32, y: f32x32, z: f32x32) -> Self {
        let (z0, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        Self::from_rows(
            [o, z0, z0, x],
            [z0, o, z0, y],
            [z0, z0, o, z],
            [z0, z0, z0, o],
        )
    }

    pub fn scale(x: f32x32, y: f32x32, z: f32x32) -> Self {
        let (z0, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        Self::from_rows(
            [x, z0, z0, z0],
            [z0, y, z0, z0],
            [z0, z0, z, z0],
            [z0, z0, z0, o],
        )
    }

    /// Rotate `angle` radians around the X axis (right-hand rule).
    pub fn rot_x(angle: f32x32) -> Self {
        let (s, c) = (angle.sin(), angle.cos());
        let (z, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        // Self::from_cols([o, z, z, z], [z, c, s, z], [z, -s, c, z], [z, z, z, o])
        Self::from_rows([o, z, z, z], [z, c, -s, z], [z, s, c, z], [z, z, z, o])
    }

    /// Rotate `angle` radians around the Y axis.
    pub fn rot_y(angle: f32x32) -> Self {
        let (s, c) = (angle.sin(), angle.cos());
        let (z, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        // Self::from_cols([c, z, -s, z], [z, o, z, z], [s, z, c, z], [z, z, z, o])
        Self::from_rows([c, z, s, z], [z, o, z, z], [-s, z, c, z], [z, z, z, o])
    }

    /// Rotate `angle` radians around the Z axis.
    pub fn rot_z(angle: f32x32) -> Self {
        let (s, c) = (angle.sin(), angle.cos());
        let (z, o) = (f32x32::splat(0.0), f32x32::splat(1.0));
        // Self::from_cols([c, s, z, z], [-s, c, z, z], [z, z, o, z], [z, z, z, o])
        Self::from_rows([c, -s, z, z], [s, c, z, z], [z, z, o, z], [z, z, z, o])
    }

    /// Compose X, then Y, then Z rotations (extrinsic XYZ).
    /// Equivalent to `rot_z(z) * rot_y(y) * rot_x(x)` — X is applied first.
    pub fn rot_xyz(x: f32x32, y: f32x32, z: f32x32) -> Self {
        Self::rot_z(z) * (Self::rot_y(y)) * (Self::rot_x(x))
    }

    /// Right-handed perspective projection; depth maps to 0..=1 (wgpu convention).
    pub fn perspective(fov_y: f32x32, aspect: f32x32, near: f32x32, far: f32x32) -> Self {
        let (z, o): (f32x32, f32x32) = (f32x32::splat(0.0), f32x32::splat(1.0));
        let half: f32x32 = f32x32::splat(0.5);
        let f = o / tan_f32x32(fov_y * half);
        let neg_one: f32x32 = -f32x32::splat(1.0);
        Self::from_cols(
            [f / aspect, z, z, z],
            [z, f, z, z],
            [z, z, far / (near - far), neg_one],
            [z, z, (near * far) / (near - far), z],
        )
    }

    /// Right-handed look-at view matrix. Camera looks down -Z.
    pub fn look_at(eye: Vec3<f32x32>, target: Vec3<f32x32>, up: Vec3<f32x32>) -> Self {
        let f = (target - eye).normalize();
        let r = f.cross(&up).normalize();
        let u = r.cross(&f);
        let (z, o) = (f32x32::splat(0.0), f32x32::splat(1.0));

        // Self::from_cols(
        //     [r.x(), u.x(), -f.x(), z],
        //     [r.y(), u.y(), -f.y(), z],
        //     [r.z(), u.z(), -f.z(), z],
        //     [-r.dot(&eye), -u.dot(&eye), f.dot(&eye), o],
        // )

        Self::from_rows(
            [*r.x(), *r.y(), *r.z(), z],
            [*u.x(), *u.y(), *u.z(), z],
            [-*f.x(), -*f.y(), -*f.z(), z],
            [z, z, z, o],
        ) * Self::from_rows(
            [o, z, z, -*eye.x()],
            [z, o, z, -*eye.y()],
            [z, z, o, -*eye.z()],
            [z, z, z, o],
        )
    }

    pub fn transpose(&self) -> Mat4<f32x32> {
        Mat4::from_cols(
            [
                self.cols[0][0],
                self.cols[1][0],
                self.cols[2][0],
                self.cols[3][0],
            ],
            [
                self.cols[0][1],
                self.cols[1][1],
                self.cols[2][1],
                self.cols[3][1],
            ],
            [
                self.cols[0][2],
                self.cols[1][2],
                self.cols[2][2],
                self.cols[3][2],
            ],
            [
                self.cols[0][3],
                self.cols[1][3],
                self.cols[2][3],
                self.cols[3][3],
            ],
        )
    }

    // pub fn mul_dir(&self, v: Vec3<T>) -> Vec3<T> {
    //     let (x, y, z) = (v.x(), v.y(), v.z());
    //     Vec3::new(
    //         self.cols[0][0] * x + self.cols[1][0] * y + self.cols[2][0] * z,
    //         self.cols[0][1] * x + self.cols[1][1] * y + self.cols[2][1] * z,
    //         self.cols[0][2] * x + self.cols[1][2] * y + self.cols[2][2] * z,
    //     )
    // }

    // pub fn project_point(&self, v: Vec3<T>) -> [T; 4] {
    //     let (x, y, z) = (v.x(), v.y(), v.z());
    //     let px = self.cols[0][0] * x + self.cols[1][0] * y + self.cols[2][0] * z + self.cols[3][0];
    //     let py = self.cols[0][1] * x + self.cols[1][1] * y + self.cols[2][1] * z + self.cols[3][1];
    //     let pz = self.cols[0][2] * x + self.cols[1][2] * y + self.cols[2][2] * z + self.cols[3][2];
    //     let pw = self.cols[0][3] * x + self.cols[1][3] * y + self.cols[2][3] * z + self.cols[3][3];
    //     [px / pw, py / pw, pz / pw, pw]
    // }
}

impl std::ops::Mul for Mat4<f32x32> {
    type Output = Mat4<f32x32>;
    fn mul(self, rhs: Self) -> Self::Output {
        self.mul_mat(rhs)
    }
}
impl std::ops::Mul<Vec3<f32x32>> for Mat4<f32x32> {
    type Output = Vec3<f32x32>;
    fn mul(self, rhs: Vec3<f32x32>) -> Self::Output {
        self.mul_point(rhs)
    }
}

#[cfg(test)]
mod tests {

    use super::*;

    #[test]
    fn identity_vec3_mul() {
        let res = Mat4::identity() * Vec3::new_one(f32x32::splat(10.0f32));
        assert_eq!(res, Vec3::new_one(f32x32::splat(10.0)));
    }
    #[test]
    fn translate_vec3_mul() {
        let res = Mat4::translation(f32x32::splat(10.0), f32x32::splat(3.0), -f32x32::splat(4.0))
            * Vec3::new_one(f32x32::splat(10.0f32));
        assert_eq!(
            res,
            Vec3::new(f32x32::splat(20.0), f32x32::splat(13.0), f32x32::splat(6.0))
        );
    }

    #[test]
    fn scal_vec3_mul() {
        let res = Mat4::scale(-f32x32::splat(2.0), f32x32::splat(3.0), -f32x32::splat(0.5))
            * Vec3::new_one(f32x32::splat(10.0f32));
        assert_eq!(
            res,
            Vec3::new(
                f32x32::splat(-20.0),
                f32x32::splat(30.0),
                f32x32::splat(-5.0)
            )
        );
    }

    #[test]
    fn rotate_vec3_mul() {
        let res = Mat4::rot_xyz(f32x32::splat(0.3), f32x32::splat(0.3), f32x32::splat(0.3))
            * Vec3::new_one(f32x32::splat(10.0f32));
        assert_eq!(
            res,
            Vec3::new(
                f32x32::splat(10.708221),
                f32x32::splat(10.219080),
                f32x32::splat(8.994689)
            )
        );
    }
}
