use std::simd::prelude::*;

use SIMD_GameDeve_Math_Lib::{EAnglef32x32, Mat4f32x32, Vec3f32x32, math::scalar::vec::Vec3};
use bytemuck::{Pod, Zeroable, cast_slice};
use wgpu::{BindGroup, Buffer};

use crate::renderer::init::App;
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct Camera {
    view_mat: Mat4f32x32,
    prespective_mat: Mat4f32x32,
    pub position: Vec3f32x32,
    pub look_at: Vec3f32x32,
    pub rot: EAnglef32x32,
}

impl Camera {
    pub fn new(wh: (u32, u32)) -> Self {
        let position = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(5.0), f32x32::splat(10.0));
        let mut rot = EAnglef32x32::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(0.0));

        rot.set_p(f32x32::splat(-1.0).to_radians());
        rot.set_y(f32x32::splat(-90.0).to_radians());
        let forward = rot.to_vec3();
        let look_at = position + forward;

        Camera {
            view_mat: Mat4f32x32::look_at(
                position,
                look_at,
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
            ),
            prespective_mat: Mat4f32x32::perspective_reverse_z(
                f32x32::splat(90.0).to_radians(),
                f32x32::splat(wh.0 as f32 / wh.1 as f32),
                f32x32::splat(0.1),
                f32x32::splat(100000.0),
            ),
            position,
            look_at,
            rot,
        }
    }

    pub fn look_at(&mut self, eye: Vec3f32x32, target: Vec3f32x32, up: Vec3f32x32) {
        self.view_mat = Mat4f32x32::look_at(eye, target, up);
    }

    pub fn move_cam(&mut self, speed: Vec3f32x32) {
        self.position = self.position + speed;
        self.look_at = self.look_at + speed;
        self.view_mat = Mat4f32x32::look_at(
            self.position,
            self.look_at,
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
        );
    }

    pub fn rotate(&mut self, x: f32x32, y: f32x32) {
        self.rot.set_p(self.rot.get_p() + x);
        self.rot.set_y(self.rot.get_y() + y);
        let forward = self.rot.to_vec3();
        self.look_at = self.position + forward;
        // let rotateion_mat = Mat4f32x32::rot_xyz(rot.x(), rot.y(), rot.z());
        // self.look_at = (rotateion_mat * look_at) + self.position;
        // println!("{:#?}", self.rot);
        self.view_mat = Mat4f32x32::look_at(
            self.position,
            self.look_at,
            Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0)),
        );
    }
}
