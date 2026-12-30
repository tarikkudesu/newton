use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_joint_3d,
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, get_frame_time, get_rigid_body_3d,
    init_world, rigid_body_3d_dimensions, rigid_body_3d_position, rigid_body_3d_rotation,
    set_world_gravity, set_world_time, start_world, world_loop, RigidBody3D,
    RigidBodyType3D::Dynamic, RigidBodyType3D::Static, World,
};

use newton_renderer::{init, Event, Keycode, Models};
use simplemath::{Quat, Vec3};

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
    let mut world: World = init_world();
    let (sdl, video, mut app, mut events) = init();
    app.render_start();
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    set_world_time(&mut world, 1.0);

    let mut box_object_ids: Vec<usize> = Vec::new();

    create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);

    let bar_y = 10.0_f32;
    let spacing = 1.2_f32;
    let cube_size = Vec3::splat(0.8);

    let bar = create_box_rigid_body_3d(
        &mut world,
        Static,
        Vec3::new(0.0, bar_y, 0.0),
        Quat::IDENTITY,
        Vec3::new(7.0, 0.3, 0.3),
        1.0,
    );
    box_object_ids.push(bar);

    let x0 = (0.0 - 2.0) * spacing;
    let x1 = (1.0 - 2.0) * spacing;
    let x2 = (2.0 - 2.0) * spacing;
    let x3 = (3.0 - 2.0) * spacing;
    let x4 = (4.0 - 2.0) * spacing;
    let c00 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c01 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c02 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c03 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c10 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c11 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c12 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c13 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c20 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c21 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c22 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c23 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c30 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c31 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c32 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c33 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c40 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c41 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c42 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );
    let c43 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        1.0,
    );

    box_object_ids.push(c00);
    box_object_ids.push(c01);
    box_object_ids.push(c02);
    box_object_ids.push(c03);
    box_object_ids.push(c10);
    box_object_ids.push(c11);
    box_object_ids.push(c12);
    box_object_ids.push(c13);
    box_object_ids.push(c20);
    box_object_ids.push(c21);
    box_object_ids.push(c22);
    box_object_ids.push(c23);
    box_object_ids.push(c30);
    box_object_ids.push(c31);
    box_object_ids.push(c32);
    box_object_ids.push(c33);
    box_object_ids.push(c40);
    box_object_ids.push(c41);
    box_object_ids.push(c42);
    box_object_ids.push(c43);

    create_joint_3d(&mut world, bar, c00, Vec3::new(x0, bar_y - 0.5, 0.0));
    create_joint_3d(
        &mut world,
        c00,
        c01,
        Vec3::new(x0, bar_y - 1.0 - spacing / 2.0, 0.0),
    );
    create_joint_3d(
        &mut world,
        c01,
        c02,
        Vec3::new(x0, bar_y - 1.0 - 1.5 * spacing, 0.0),
    );
    create_joint_3d(
        &mut world,
        c02,
        c03,
        Vec3::new(x0, bar_y - 1.0 - 2.5 * spacing, 0.0),
    );
    create_joint_3d(&mut world, bar, c10, Vec3::new(x1, bar_y - 0.5, 0.0));
    create_joint_3d(
        &mut world,
        c10,
        c11,
        Vec3::new(x1, bar_y - 1.0 - spacing / 2.0, 0.0),
    );
    create_joint_3d(
        &mut world,
        c11,
        c12,
        Vec3::new(x1, bar_y - 1.0 - 1.5 * spacing, 0.0),
    );
    create_joint_3d(
        &mut world,
        c12,
        c13,
        Vec3::new(x1, bar_y - 1.0 - 2.5 * spacing, 0.0),
    );
    create_joint_3d(&mut world, bar, c20, Vec3::new(x2, bar_y - 0.5, 0.0));
    create_joint_3d(
        &mut world,
        c20,
        c21,
        Vec3::new(x2, bar_y - 1.0 - spacing / 2.0, 0.0),
    );
    create_joint_3d(
        &mut world,
        c21,
        c22,
        Vec3::new(x2, bar_y - 1.0 - 1.5 * spacing, 0.0),
    );
    create_joint_3d(
        &mut world,
        c22,
        c23,
        Vec3::new(x2, bar_y - 1.0 - 2.5 * spacing, 0.0),
    );
    create_joint_3d(&mut world, bar, c30, Vec3::new(x3, bar_y - 0.5, 0.0));
    create_joint_3d(
        &mut world,
        c30,
        c31,
        Vec3::new(x3, bar_y - 1.0 - spacing / 2.0, 0.0),
    );
    create_joint_3d(
        &mut world,
        c31,
        c32,
        Vec3::new(x3, bar_y - 1.0 - 1.5 * spacing, 0.0),
    );
    create_joint_3d(
        &mut world,
        c32,
        c33,
        Vec3::new(x3, bar_y - 1.0 - 2.5 * spacing, 0.0),
    );
    create_joint_3d(&mut world, bar, c40, Vec3::new(x4, bar_y - 0.5, 0.0));
    create_joint_3d(
        &mut world,
        c40,
        c41,
        Vec3::new(x4, bar_y - 1.0 - spacing / 2.0, 0.0),
    );
    create_joint_3d(
        &mut world,
        c41,
        c42,
        Vec3::new(x4, bar_y - 1.0 - 1.5 * spacing, 0.0),
    );
    create_joint_3d(
        &mut world,
        c42,
        c43,
        Vec3::new(x4, bar_y - 1.0 - 2.5 * spacing, 0.0),
    );

    let projectile_total = 5;
    let projectile_mass = 2.0_f32;
    let projectile_speed = 18.0_f32;
    let projectile_radius = 1.35_f32;
    let projectile_interval = 2.0_f32;
    let projectile_origin = Vec3::new(2.0, 7.0, 6.0);
    let projectile_target = Vec3::new(-2.0, 7.0, -6.0);
    let projectile_direction = (projectile_target - projectile_origin).normalize();
    let mut projectile_ids: Vec<usize> = Vec::new();
    let mut projectile_timer = 0.0_f32;
    let mut projectiles_fired = 0;

    loop {
        let frame_time = get_frame_time(&mut world);

        projectile_timer += frame_time;
        if projectile_timer >= projectile_interval && projectiles_fired < projectile_total {
            projectile_timer = 0.0;
            let id = create_sphere_rigid_body_3d(
                &mut world,
                Dynamic,
                projectile_origin,
                projectile_radius,
                projectile_mass,
            );
            projectile_ids.push(id);
            let impulse = projectile_direction * projectile_speed * projectile_mass;
            apply_impulse_to_rigid_body_3d(&mut world, id, impulse);
            projectiles_fired += 1;
        }

        world_loop(&mut world, frame_time);
        // draw objects
    }
}
