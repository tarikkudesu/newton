use core::simd::prelude::*;
use std::{
    ops::{Add, Div, Index, Mul, Sub},
    process::Output,
    simd::{SimdElement, StdFloat},
};
#[repr(C)]
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Vec3<T> {
    x: T,
    y: T,
    z: T,
}
impl<T: Copy> Vec3<T> {
    pub fn new(x: T, y: T, z: T) -> Vec3<T> {
        Vec3 { x, y, z }
    }

    pub fn new_one(all: T) -> Vec3<T> {
        Vec3 {
            x: all,
            y: all,
            z: all,
        }
    }

    pub fn x(&self) -> &T {
        &self.x
    }
    pub fn y(&self) -> &T {
        &self.y
    }
    pub fn z(&self) -> &T {
        &self.z
    }
    pub fn x_mut(&mut self) -> &mut T {
        &mut self.x
    }
    pub fn y_mut(&mut self) -> &mut T {
        &mut self.y
    }
    pub fn z_mut(&mut self) -> &mut T {
        &mut self.z
    }
}

unsafe impl<T: bytemuck::Zeroable> bytemuck::Zeroable for Vec3<T> {}
unsafe impl<T: bytemuck::Pod> bytemuck::Pod for Vec3<T> {}
// impl Vec3<bool> {
//     pub fn as_f32(&self) -> Vec3<impl Float> {
//         Vec3 {
//             x: (self.x as u8) as f32,
//             y: (self.y as u8) as f32,
//             z: (self.z as u8) as f32,
//         }
//     }
// }

impl Vec3<f32x32> {
    // pub fn as_vec3_f32(&self) -> Vec3<f32> {
    //     Vec3::new(self.x.as_(), self.y.as_(), self.z.as_())
    // }
    // pub fn as_vec3_f64(&self) -> Vec3<f64> {
    //     Vec3::new(self.x.as_(), self.y.as_(), self.z.as_())
    // }

    pub fn length(&self) -> f32x32 {
        (self
            .x
            .mul_add(self.x, self.y.mul_add(self.y, self.z * self.z)))
        .sqrt()
    }

    pub fn index(&self, index: u8) -> Vec3<&f32> {
        Vec3::new(
            self.x.index(index as usize),
            self.y.index(index as usize),
            self.z.index(index as usize),
        )
    }
    pub fn copy_lane(s: &f32x32, d: &mut f32x32, src: usize, dst: usize) {
        d[dst] = s[src];
    }

    fn copy_lane_vec3(s: &Self, d: &mut Self, src: usize, dst: usize) {
        Self::copy_lane(s.x(), d.x_mut(), src, dst);
        Self::copy_lane(s.y(), d.y_mut(), src, dst);
        Self::copy_lane(s.z(), d.z_mut(), src, dst);
    }

    pub fn length_sqrt(&self) -> f32x32 {
        self.x
            .mul_add(self.x, self.y.mul_add(self.y, self.z * self.z))
    }

    pub fn normalize(&self) -> Vec3<f32x32> {
        let len = self.length();
        *self / len
    }

    pub fn dot(&self, rhs: &Self) -> f32x32 {
        self.x.mul_add(rhs.x, self.y.mul_add(rhs.y, self.z * rhs.z))
    }

    pub fn lerp(current: &Self, goal: &Self, t: f32x32) -> Vec3<f32x32> {
        let t = t.simd_clamp(f32x32::splat(0.0), f32x32::splat(1.0));
        let diff = *goal - *current;
        *current + diff * Vec3::new_one(t)
    }
    pub fn select(&self, mask: &mask32x32, false_select: &Self) -> Self {
        Self {
            x: mask.select(self.x, false_select.x),
            y: mask.select(self.y, false_select.y),
            z: mask.select(self.z, false_select.z),
        }
    }
    pub fn select_vec3(&self, mask: &Vec3<mask32x32>, false_select: &Self) -> Self {
        Self {
            x: mask.x.select(self.x, false_select.x),
            y: mask.y.select(self.y, false_select.y),
            z: mask.z.select(self.z, false_select.z),
        }
    }
    pub fn gt(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_gt(rhs.x),
            y: self.y.simd_gt(rhs.y),
            z: self.z.simd_gt(rhs.z),
        }
    }
    pub fn ge(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_ge(rhs.x),
            y: self.y.simd_ge(rhs.y),
            z: self.z.simd_ge(rhs.z),
        }
    }
    pub fn lt(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_lt(rhs.x),
            y: self.y.simd_lt(rhs.y),
            z: self.z.simd_lt(rhs.z),
        }
    }
    pub fn le(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_le(rhs.x),
            y: self.y.simd_le(rhs.y),
            z: self.z.simd_le(rhs.z),
        }
    }
    pub fn eq(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_eq(rhs.x),
            y: self.y.simd_eq(rhs.y),
            z: self.z.simd_eq(rhs.z),
        }
    }
    pub fn ne(&self, rhs: &Self) -> Vec3<mask32x32> {
        Vec3 {
            x: self.x.simd_ne(rhs.x),
            y: self.y.simd_ne(rhs.y),
            z: self.z.simd_ne(rhs.z),
        }
    }
    pub fn min(&self, rhs: &Self) -> Self {
        Vec3 {
            x: self.x.simd_min(rhs.x),
            y: self.y.simd_min(rhs.y),
            z: self.z.simd_min(rhs.z),
        }
    }
    pub fn max(&self, rhs: &Self) -> Self {
        Vec3 {
            x: self.x.simd_max(rhs.x),
            y: self.y.simd_max(rhs.y),
            z: self.z.simd_max(rhs.z),
        }
    }
    pub fn clamp(&self, min: Vec3<f32x32>, max: Vec3<f32x32>) -> Vec3<f32x32> {
        Vec3 {
            x: self.x.simd_clamp(min.x, max.x),
            y: self.y.simd_clamp(min.y, max.y),
            z: self.z.simd_clamp(min.z, max.z),
        }
    }

    pub fn mul_add(&self, mul: Self, add: Self) -> Self {
        Vec3 {
            x: self.x.mul_add(mul.x, add.x),
            y: self.y.mul_add(mul.y, add.y),
            z: self.z.mul_add(mul.z, add.z),
        }
    }
    /// truth table of (res.x >= goal.x) * (goal.x > 0.0.into())
    /// cond  | false | true
    /// false | false | false
    /// true  | false | true
    /// truth table of !(res.x >= goal.x) * !(goal.x > 0.0.into())
    /// cond  | false | true
    /// false | true  | false
    /// true  | false | false
    pub fn aproach(current: &Self, goal: &Self, dt: f32x32) -> Vec3<f32x32> {
        let diff_normalized = (*goal - *current).normalize();
        let res = *current + diff_normalized * Vec3::new_one(dt);
        let res_to_goal_sign = (goal.x - res.x).simd_ge(f32x32::splat(0.0));
        let condition = res_to_goal_sign.simd_ne(diff_normalized.x.simd_ge(f32x32::splat(0.0)));
        goal.select(&condition, &res)
    }

    pub fn cross(&self, rhs: &Vec3<f32x32>) -> Vec3<f32x32> {
        Vec3::new(
            self.y * rhs.z - self.z * rhs.y,
            self.z * rhs.x - self.x * rhs.z,
            self.x * rhs.y - self.y * rhs.x,
        )
    }

    pub fn axis_aligned_rotation(&self, angle: &f32x32, axis: &Self) -> Self {
        *self * angle.cos()
            + ((*axis * self.dot(axis)) * (f32x32::splat(1.0) - angle.cos()))
            + (axis.cross(self) * angle.sin())
    }

    pub fn is_finite(&self) -> mask32x32 {
        self.x().is_finite() & self.y().is_finite() & self.z().is_finite()
    }
}

impl<T: Add<Output = T>> std::ops::Add<Vec3<T>> for Vec3<T> {
    type Output = Vec3<T>;
    fn add(self, rhs: Vec3<T>) -> Self::Output {
        Vec3 {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}
impl<T: Sub<Output = T>> std::ops::Sub<Vec3<T>> for Vec3<T> {
    type Output = Vec3<T>;
    fn sub(self, rhs: Vec3<T>) -> Self::Output {
        Vec3 {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

impl<T: std::ops::Neg<Output = T>> std::ops::Neg for Vec3<T> {
    type Output = Vec3<T>;
    fn neg(self) -> Self::Output {
        Vec3 {
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }
}
impl<T: Mul<Output = T> + Copy> std::ops::Mul<T> for Vec3<T> {
    type Output = Vec3<T>;

    fn mul(self, rhs: T) -> Self::Output {
        Vec3 {
            x: self.x * rhs,
            y: self.y * rhs,
            z: self.z * rhs,
        }
    }
}

impl<T: Div<Output = T> + Copy> std::ops::Div<T> for Vec3<T> {
    type Output = Vec3<T>;

    fn div(self, rhs: T) -> Self::Output {
        Vec3 {
            x: self.x / rhs,
            y: self.y / rhs,
            z: self.z / rhs,
        }
    }
}
impl std::ops::Mul<mask32x32> for Vec3<f32x32> {
    type Output = Vec3<f32x32>;

    fn mul(self, rhs: mask32x32) -> Self::Output {
        self.select(&rhs, &Vec3::new_one(f32x32::splat(0.0)))
    }
}
impl std::ops::Mul<Vec3<mask32x32>> for Vec3<f32x32> {
    type Output = Vec3<f32x32>;

    fn mul(self, rhs: Vec3<mask32x32>) -> Self::Output {
        self.select_vec3(&rhs, &Vec3::new_one(f32x32::splat(0.0)))
    }
}

impl<T: Mul<Output = T>> std::ops::Mul<Vec3<T>> for Vec3<T> {
    type Output = Vec3<T>;

    fn mul(self, rhs: Vec3<T>) -> Self::Output {
        Vec3 {
            x: self.x * rhs.x,
            y: self.y * rhs.y,
            z: self.z * rhs.z,
        }
    }
}

impl<T: Div<Output = T>> std::ops::Div<Vec3<T>> for Vec3<T> {
    type Output = Vec3<T>;

    fn div(self, rhs: Vec3<T>) -> Self::Output {
        Vec3 {
            x: self.x / rhs.x,
            y: self.y / rhs.y,
            z: self.z / rhs.z,
        }
    }
}

#[cfg(test)]
mod tests {
    type Vec3f32x32 = Vec3<f32x32>;

    use super::*;
    #[test]
    fn simd_add_vec3() {
        let vec1 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));
        let vec2 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));

        assert_eq!(
            vec1 + vec2,
            Vec3f32x32::new(f32x32::splat(2.0), f32x32::splat(4.0), f32x32::splat(6.0))
        );
    }
    #[test]
    fn simd_sub_vec3() {
        let vec1 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));
        let vec2 = Vec3f32x32::new(f32x32::splat(2.0), f32x32::splat(6.0), f32x32::splat(5.0));
        assert_eq!(
            vec1 - vec2,
            Vec3f32x32::new(
                -f32x32::splat(1.0),
                -f32x32::splat(4.0),
                -f32x32::splat(2.0)
            )
        );
    }
    #[test]
    fn simd_mul_vec3() {
        let vec1 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));
        assert_eq!(
            vec1 * f32x32::splat(2.0),
            Vec3f32x32::new(f32x32::splat(2.0), f32x32::splat(4.0), f32x32::splat(6.0))
        );
    }
    #[test]
    fn simd_div_vec3() {
        let vec1 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));
        assert_eq!(
            vec1 / f32x32::splat(2.0),
            Vec3f32x32::new(f32x32::splat(0.5), f32x32::splat(1.0), f32x32::splat(1.5))
        );
    }
    #[test]
    fn simd_length_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(1.0f32),
            f32x32::splat(2.0),
            f32x32::splat(3.0),
        );
        assert_eq!(vec1.length(), f32x32::splat(3.7416575));
    }

    #[test]
    fn length_sqrt_vec3() {
        let vec1 = Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(2.0), f32x32::splat(3.0));
        assert_eq!(vec1.length_sqrt(), f32x32::splat(14.0));
    }
    #[test]
    fn normalize_f32_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(1.0f32),
            f32x32::splat(2.0),
            f32x32::splat(3.0),
        );
        assert_eq!(
            vec1.normalize(),
            Vec3f32x32::new(
                f32x32::splat(0.26726124),
                f32x32::splat(0.5345225),
                f32x32::splat(0.8017837)
            )
        );
        assert_eq!(vec1.normalize().length(), f32x32::splat(0.99999994));
    }

    #[test]
    fn dot_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(10.0f32),
            f32x32::splat(10.0),
            f32x32::splat(10.0),
        );
        let vec2 = Vec3f32x32::new(
            -f32x32::splat(10.0f32),
            -f32x32::splat(10.0),
            -f32x32::splat(10.0),
        );
        assert_eq!(
            vec1.normalize().dot(&vec2.normalize()),
            f32x32::splat(-0.99999994)
        );

        let vec1 = Vec3f32x32::new(
            f32x32::splat(10.0f32),
            f32x32::splat(10.0),
            f32x32::splat(10.0),
        );
        let vec2 = Vec3f32x32::new(
            f32x32::splat(10.0f32),
            f32x32::splat(10.0),
            f32x32::splat(10.0),
        );

        assert_eq!(
            vec1.normalize().dot(&vec2.normalize()),
            f32x32::splat(0.99999994)
        );

        let vec1 = Vec3f32x32::new(
            f32x32::splat(20.0f32),
            f32x32::splat(30.0),
            f32x32::splat(20.0),
        );
        let vec2 = Vec3f32x32::new(
            -f32x32::splat(30.0f32),
            f32x32::splat(40.0),
            -f32x32::splat(30.0),
        );

        assert_eq!(
            vec1.normalize().dot(&vec2.normalize()),
            f32x32::splat(3.8392734e-8)
        );
    }
    #[test]
    fn lerp_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(0.0f32),
            f32x32::splat(0.0),
            f32x32::splat(0.0),
        );
        let vec2 = Vec3f32x32::new(
            -f32x32::splat(10.0f32),
            f32x32::splat(30.0),
            f32x32::splat(10.0),
        );
        assert_eq!(
            Vec3f32x32::lerp(&vec1, &vec2, f32x32::splat(0.5)),
            Vec3f32x32::new(-f32x32::splat(5.0), f32x32::splat(15.0), f32x32::splat(5.0))
        );
    }
    #[test]
    fn lerp_dt_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(0.0f32),
            f32x32::splat(0.0),
            f32x32::splat(0.0),
        );
        let vec2 = Vec3f32x32::new(
            -f32x32::splat(10.0f32),
            f32x32::splat(30.0),
            f32x32::splat(10.0),
        );
        assert_eq!(
            Vec3f32x32::aproach(&vec1, &vec2, f32x32::splat(2.0)),
            (vec2 - vec1).normalize() * f32x32::splat(2.0)
        );
        assert_eq!(
            Vec3f32x32::aproach(&vec1, &vec2, f32x32::splat(70.0)),
            Vec3f32x32::new(
                -f32x32::splat(10.0f32),
                f32x32::splat(30.0),
                f32x32::splat(10.0)
            )
        );
    }
    #[test]
    fn cross_vec3() {
        let vec1 = Vec3f32x32::new(
            f32x32::splat(0.0f32),
            f32x32::splat(1.0),
            f32x32::splat(0.0),
        );
        let vec2 = Vec3f32x32::new(
            f32x32::splat(1.0f32),
            f32x32::splat(0.0),
            f32x32::splat(0.0),
        );
        assert_eq!(
            vec1.cross(&vec2),
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(0.0), -f32x32::splat(1.0))
        );
        assert_eq!(
            vec2.cross(&vec1),
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(1.0))
        );
        let vec1 = Vec3f32x32::new(
            -f32x32::splat(2.0f32),
            f32x32::splat(5.0),
            f32x32::splat(3.0),
        );
        let vec2 = Vec3f32x32::new(
            f32x32::splat(1.0f32),
            f32x32::splat(4.0),
            -f32x32::splat(2.0),
        );
        assert_eq!(
            vec1.cross(&vec2),
            Vec3f32x32::new(
                -f32x32::splat(22.0000),
                -f32x32::splat(1.0000),
                -f32x32::splat(13.0000)
            )
        );
        assert_eq!(
            vec2.cross(&vec1),
            Vec3f32x32::new(
                f32x32::splat(22.0000),
                f32x32::splat(1.0000),
                f32x32::splat(13.0000)
            )
        );
    }
}
