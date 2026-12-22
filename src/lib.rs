#![feature(portable_simd)]
mod collision_detection;
mod collision_response;
mod physics_math;
pub mod renderer;
mod rigid_body_3d;
mod world;
pub use glam::{Mat3, Quat, Vec3};
pub use rigid_body_3d::{
    rigid_body_3d_angular_velocity, rigid_body_3d_dimensions, rigid_body_3d_position,
    rigid_body_3d_rotation, rigid_body_3d_velocity, BoxRigidBody3D, PlaneRigidBody3D, RigidBody3D,
    RigidBodyShape3D, RigidBodyType3D, SphereRigidBody3D, Transform3D,
};
pub use world::{
    apply_force_at_point_to_rigid_body_3d, apply_force_to_rigid_body_3d,
    apply_impulse_to_rigid_body_3d, apply_torque_to_rigid_body_3d, create_box_rigid_body_3d,
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, destroy_rigid_body_3d, destroy_world,
    get_rigid_body_3d, init_world, set_world_gravity, set_world_time, start_world, stop_world,
    world_loop, Collision3D, World,
};
