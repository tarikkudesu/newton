use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_mesh_rigid_body_3d, create_plane_rigid_body_3d,
    get_frame_time, get_rigid_body_3d, init_world, rigid_body_3d_position, rigid_body_3d_rotation,
    set_world_gravity, set_world_time, start_world, world_loop, RigidBody3D,
    RigidBodyType3D::Dynamic,
};

use simplemath::{Quat, Vec3};

use newton_renderer::{init, Event, Keycode, Models};

fn set_mesh_transform(
    models: &mut Models,
    mesh: u8,
    position: [f32; 3],
    rotation_xyz: [f32; 3],
    scale: [f32; 3],
) {
    let lane = usize::from(mesh);

    models.positions.x_mut()[lane] = position[0];
    models.positions.y_mut()[lane] = position[1];
    models.positions.z_mut()[lane] = position[2];

    models.rotation.x_mut()[lane] = rotation_xyz[0];
    models.rotation.y_mut()[lane] = rotation_xyz[1];
    models.rotation.z_mut()[lane] = rotation_xyz[2];

    models.scal.x_mut()[lane] = scale[0];
    models.scal.y_mut()[lane] = scale[1];
    models.scal.z_mut()[lane] = scale[2];
}

fn set_body_mesh_transform(models: &mut Models, mesh: u8, body: &RigidBody3D, scale: [f32; 3]) {
    let position = rigid_body_3d_position(body);
    let q = rigid_body_3d_rotation(body);

    // Extract angles for Rz * Ry * Rx from the quaternion's rotation matrix.
    let r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    let r10 = 2.0 * (q.x * q.y + q.w * q.z);
    let r20 = 2.0 * (q.x * q.z - q.w * q.y);
    let cos_y = r00.hypot(r10);
    let y = (-r20).atan2(cos_y);
    let (x, z) = if cos_y > 1e-6 {
        let r21 = 2.0 * (q.y * q.z + q.w * q.x);
        let r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        (r21.atan2(r22), r10.atan2(r00))
    } else {
        // At Y = ±90°, choose Z = 0 and put the combined rotation in X.
        let r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
        let r12 = 2.0 * (q.y * q.z - q.w * q.x);
        ((-r12).atan2(r11), 0.0)
    };

    set_mesh_transform(
        models,
        mesh,
        [position.x, position.y, position.z],
        [x, y, z],
        scale,
    );
}

fn main() {
    let mut world = init_world();
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    set_world_time(&mut world, 0.6);

    create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);

    for (file, size, position) in [
        ("models/humanoid.obj", 3.0, Vec3::new(0.0, 23.0, 0.0)),
        ("models/building.obj", 15.0, Vec3::new(1.5, 5.0, 0.0)),
        ("models/building.obj", 15.0, Vec3::new(-1.5, 5.0, 0.0)),
    ] {
        let vertices = Vec::new();
        let id = create_mesh_rigid_body_3d(
            &mut world,
            Dynamic,
            position,
            Quat::IDENTITY,
            vertices,
            20.0,
        );
    }

    let projectile_mass = 40.0_f32;
    let projectile_speed = 25.0_f32;
    let projectile_interval = 1.0_f32;
    let projectile_origin = Vec3::new(0.0, 5.0, -20.0);
    let projectile_target = Vec3::new(0.0, 5.0, 20.0);
    let projectile_direction = (projectile_target - projectile_origin).normalize();
    let mut projectile_timer = 0.0_f32;
    let mut done = false;

    loop {
        let frame_time = get_frame_time(&mut world);

        projectile_timer += frame_time;
        if projectile_timer >= projectile_interval && done == false {
            projectile_timer = 0.0;
            let vertices = Vec::new();
            let id = create_mesh_rigid_body_3d(
                &mut world,
                Dynamic,
                Vec3::new(0.0, 12.0, -20.0),
                Quat::IDENTITY,
                vertices,
                projectile_mass,
            );
            let impulse = projectile_direction * projectile_speed * projectile_mass;
            apply_impulse_to_rigid_body_3d(&mut world, id, impulse);
            done = true;
        }

        world_loop(&mut world, frame_time);
    }
}
