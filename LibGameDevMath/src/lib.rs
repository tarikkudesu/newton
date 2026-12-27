#![feature(portable_simd)]
pub use crate::math::scalar::common;
use crate::math::scalar::{eangle::EAngle, matrix::Mat4, quat::Quat, vec::Vec3};
use std::simd::prelude::*;
pub type Vec3f32x32 = Vec3<f32x32>;
pub type Mat4f32x32 = Mat4<f32x32>;
pub type EAnglef32x32 = EAngle<f32x32>;
pub type QUatf32x32 = Quat<f32x32>;
pub fn add(left: u64, right: u64) -> u64 {
    left + right
}
pub mod math;
#[cfg(test)]
mod tests {}
