mod collision_detection;
mod collision_response;
mod rigid_body_3d;
mod physics_math;
mod world;

pub use glam::{Mat3, Quat, Vec3};
pub use rigid_body_3d::{
    rigid_body_3d_angular_velocity,
    rigid_body_3d_dimensions,
    rigid_body_3d_position,
    rigid_body_3d_rotation,
    rigid_body_3d_velocity,
    RigidBody3D,
    BoxRigidBody3D,
    PlaneRigidBody3D,
    SphereRigidBody3D,
    RigidBodyShape3D,
    RigidBodyType3D,
    Transform3D,
};
pub use world::{
    init_world,
    stop_world,
    world_loop,
    start_world,
    destroy_world,
    set_world_time,
    set_world_gravity,
    get_rigid_body_3d,
    destroy_rigid_body_3d,
    create_box_rigid_body_3d,
    create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d,
    apply_force_to_rigid_body_3d,
    apply_torque_to_rigid_body_3d,
    apply_impulse_to_rigid_body_3d,
    apply_force_at_point_to_rigid_body_3d,
    Collision3D,
    World,
};
