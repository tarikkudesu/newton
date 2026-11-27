use newton::{
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, get_rigid_body_3d,
    init_world, rigid_body_3d_position, start_world, world_loop, RigidBodyType3D, Vec3,
};

fn main() {
    let mut world = init_world();
    create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);
    let ball = create_sphere_rigid_body_3d(
        &mut world, RigidBodyType3D::Dynamic, Vec3::new(0.0, 5.0, 0.0), 0.5, 1.0,
    );

    start_world(&mut world);
    for frame in 0..120 {
        world_loop(&mut world, 1.0 / 60.0);
        if frame % 30 == 29 {
            let position = rigid_body_3d_position(get_rigid_body_3d(&world, ball).unwrap());
            println!("t={:.1}s  height={:.2}m", world.time(), position.y);
        }
    }
}
