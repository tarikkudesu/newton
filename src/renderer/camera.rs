use std::simd::prelude::*;

use bytemuck::{cast_slice, Pod, Zeroable};
use wgpu::{BindGroup, Buffer};
use SIMD_GameDeve_Math_Lib::{Mat4f32x32, Vec3f32x32};

use crate::renderer::init::App;
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct Camera {
    view_mat: Mat4f32x32,
    prespective_mat: Mat4f32x32,
    position: Vec3f32x32,
    look_at: Vec3f32x32,
}

impl Camera {
    pub fn new(wh: (u32, u32)) -> Self {
        let position = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(3.0), f32x32::splat(0.0));
        let look_at = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(2.0), f32x32::splat(-5.0));

        Camera {
            view_mat: Mat4f32x32::look_at(
                position,
                look_at,
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
            ),
            prespective_mat: Mat4f32x32::perspective(
                f32x32::splat(90.0),
                f32x32::splat(wh.0 as f32 / wh.1 as f32),
                f32x32::splat(0.1),
                f32x32::splat(100000.0),
            ),
            position,
            look_at,
        }
    }

    pub fn move_cam(&mut self, speed: Vec3f32x32, app: App) {
        self.position = self.position + speed;
        self.look_at = self.look_at + speed;
        self.view_mat = Mat4f32x32::look_at(
            self.position,
            self.look_at,
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
        );
    }

    pub fn rotate(&mut self, axis: Vec3f32x32, angle: f32x32) {
        let look_at = self.look_at - self.position;
        let rotateion_mat =
            Mat4f32x32::rot_xyz(axis.x() * angle, axis.y() * angle, axis.z() * angle);
        self.look_at = (rotateion_mat * look_at) + self.position;
        self.view_mat = Mat4f32x32::look_at(
            self.position,
            self.look_at,
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
        );
    }
}
