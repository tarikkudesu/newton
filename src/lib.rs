#![feature(portable_simd)]
mod body;
mod collision;
mod joint;
mod math;
mod obj;
mod world;

pub mod renderer;

pub use glam::{Mat3, Quat, Vec3};

pub use obj::load_obj_vertices;

pub use body::{
    rigid_body_3d_position,
    rigid_body_3d_rotation,
    rigid_body_3d_velocity,
    rigid_body_3d_dimensions,
    rigid_body_3d_angular_velocity,
};
pub use body::{
    RigidBody3D,
    RigidBodyType3D,
    RigidBodyShape3D,
    MeshRigidBody3D,
    BallJoint3d,
};

pub use world::{
    apply_force_to_rigid_body_3d,
    apply_force_at_point_to_rigid_body_3d,
    apply_impulse_to_rigid_body_3d,
    apply_torque_to_rigid_body_3d,
};

pub use world::{
    create_box_rigid_body_3d,
    create_mesh_rigid_body_3d,
    create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d,
    destroy_rigid_body_3d,
    get_rigid_body_3d,
    destroy_joint_3d,
    create_joint_3d,
};

pub use world::{
    init_world,
    world_loop,
    start_world,
    destroy_world,
    set_world_gravity,
    set_world_time,
    stop_world,
};

pub use world::{Collision3D, World};
