use crate::math::world_inverse_inertia;
use simplemath::{Mat3, Quat, Vec3};
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidBodyType3D {
    Static,
    Dynamic,
}

#[derive(Clone, Copy, Debug)]
pub struct BoxRigidBody3D {
    pub(crate) half_width: f32,
    pub(crate) half_height: f32,
    pub(crate) half_depth: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct PlaneRigidBody3D {
    pub(crate) normal: Vec3,
    pub(crate) distance: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct SphereRigidBody3D {
    pub(crate) radius: f32,
}

#[derive(Clone, Debug)]
pub struct MeshRigidBody3D {
    pub(crate) vertices: Arc<Vec<Vec3>>,
    pub(crate) local_center_of_mass: Vec3,
    pub(crate) local_interior: Vec3,
    pub(crate) local_min: Vec3,
    pub(crate) local_max: Vec3,
}

impl MeshRigidBody3D {
    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }
}

#[derive(Clone, Debug)]
pub enum RigidBodyShape3D {
    Box(BoxRigidBody3D),
    Plane(PlaneRigidBody3D),
    Sphere(SphereRigidBody3D),
    Mesh(MeshRigidBody3D),
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Transform3D {
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
}

#[derive(Clone, Debug)]
pub struct RigidBody3D {
    pub(crate) shape:                   RigidBodyShape3D,
    pub(crate) rigid_body_type:         RigidBodyType3D,
    pub(crate) transform:               Transform3D,
    pub(crate) velocity:                Vec3,
    pub(crate) angular_velocity:        Vec3,
    pub(crate) accumulated_force:       Vec3,
    pub(crate) accumulated_torque:      Vec3,
    pub(crate) inverse_inertia:         Mat3,
    pub(crate) inverse_mass:            f32,
    pub(crate) bounciness:              f32,
    pub(crate) friction:                f32,
}

#[derive(Clone, Debug, Copy)]
pub struct BallJoint3d {
    pub first_rigid_body_index:     usize,
    pub second_rigid_body_index:    usize,
    pub local_anchor_a:             Vec3,
    pub local_anchor_b:             Vec3,
}

impl RigidBody3D {
    pub fn rigid_body_type(&self) -> RigidBodyType3D {
        self.rigid_body_type
    }
    pub fn shape(&self) -> RigidBodyShape3D {
        self.shape.clone()
    }
    pub fn friction(&self) -> f32 {
        self.friction
    }
    pub fn bounciness(&self) -> f32 {
        self.bounciness
    }

    pub fn set_friction(&mut self, value: f32) {
        if value.is_finite() {
            self.friction = value.clamp(0.0, 1.0);
        }
    }
    pub fn set_bounciness(&mut self, value: f32) {
        if value.is_finite() {
            self.bounciness = value.clamp(0.0, 1.0);
        }
    }
    pub fn set_velocity(&mut self, value: Vec3) {
        if self.inverse_mass > 0.0 && value.is_finite() {
            self.velocity = value;
        }
    }
    pub fn set_angular_velocity(&mut self, value: Vec3) {
        if self.inverse_mass > 0.0 && value.is_finite() {
            self.angular_velocity = value;
        }
    }

    pub(crate) fn world_inverse_inertia(&self) -> Mat3 {
        world_inverse_inertia(self.inverse_inertia, self.transform.rotation)
    }
    pub(crate) fn local_center_of_mass(&self) -> Vec3 {
        match &self.shape {
            RigidBodyShape3D::Mesh(mesh) => mesh.local_center_of_mass,
            _ => Vec3::ZERO,
        }
    }
    pub(crate) fn world_center_of_mass(&self) -> Vec3 {
        self.transform.position + self.transform.rotation * self.local_center_of_mass()
    }
    pub(crate) fn half_dimensions(&self) -> Vec3 {
        match self.shape {
            RigidBodyShape3D::Box(b) => Vec3::new(b.half_width, b.half_height, b.half_depth),
            _ => Vec3::ZERO,
        }
    }
}

pub fn rigid_body_3d_velocity(body: &RigidBody3D) -> Vec3 {
    body.velocity
}
pub fn rigid_body_3d_position(body: &RigidBody3D) -> Vec3 {
    body.transform.position
}
pub fn rigid_body_3d_rotation(body: &RigidBody3D) -> Quat {
    body.transform.rotation
}
pub fn rigid_body_3d_angular_velocity(body: &RigidBody3D) -> Vec3 {
    body.angular_velocity
}
pub fn rigid_body_3d_dimensions(body: &RigidBody3D) -> Vec3 {
    match &body.shape {
        RigidBodyShape3D::Box(_)                            => body.half_dimensions() * 2.0,
        RigidBodyShape3D::Sphere(s)     => Vec3::splat(s.radius * 2.0),
        RigidBodyShape3D::Plane(_)                          => Vec3::ZERO,
        RigidBodyShape3D::Mesh(m)         => m.local_max - m.local_min,
    }
}
