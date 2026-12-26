#![feature(portable_simd)]

use newton::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_joint_3d,
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, get_rigid_body_3d, init_world,
    rigid_body_3d_dimensions, rigid_body_3d_position, rigid_body_3d_rotation, set_world_gravity,
    set_world_time, start_world, world_loop, Quat, RigidBody3D, RigidBodyType3D, Vec3, World,
};

use crate::renderer::init::run;
mod renderer;

fn main() {
    println!("Run the falling sphere example with: cargo run --example falling_sphere");
    run();
}
