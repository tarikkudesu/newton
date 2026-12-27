
use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d, get_rigid_body_3d, init_world, rigid_body_3d_dimensions,
    rigid_body_3d_position, rigid_body_3d_rotation, start_world, world_loop, RigidBody3D,
    RigidBodyType3D::Dynamic, get_frame_time
};

use simplemath::{Vec3, Quat};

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
    create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);

    let mut boxes = Vec::new();
    let mut row_base = 0.0;
    for (count, spacing, size) in [
        (3, 2.4, Vec3::new(1.5, 1.75, 0.9)),
        (2, 2.4, Vec3::new(1.6, 0.44, 2.35)),
        (4, 1.3, Vec3::new(1.3, 1.2, 0.74)),
        (2, 2.4, Vec3::new(1.6, 0.4, 2.35)),
        (6, 0.8, Vec3::new(0.9, 0.65, 0.52)),
    ] {
        let y = row_base + size.y * 0.5;
        for index in 0..count {
            let z = (index as f32 - (count - 1) as f32 * 0.5) * spacing;
            boxes.push(create_box_rigid_body_3d(
                &mut world,
                Dynamic,
                Vec3::new(3.5, y, z),
                Quat::IDENTITY,
                size,
                1.0,
            ));
        }
        row_base += size.y;
    }

    let projectile_interval = 2.0;
    let projectile_total = 1;
    let projectile_origin = Vec3::new(-7.5, 0.6, -0.25);
    let projectile_velocity = Vec3::new(15.0, 5.65, 0.0);
    let projectile_radius = 0.6;
    let projectile_mass = 20.0;
    let mut projectile_ids = Vec::new();
    let mut projectile_timer = 0.0;

    loop {
        let frame_time = get_frame_time(&mut world);
        projectile_timer += frame_time;
        if projectile_timer >= projectile_interval && projectile_ids.len() < projectile_total {
            projectile_timer = 0.0;
            if projectile_ids.is_empty() {
                start_world(&mut world);
            }
            let id = create_sphere_rigid_body_3d(
                &mut world,
                Dynamic,
                projectile_origin,
                projectile_radius,
                projectile_mass,
            );
            apply_impulse_to_rigid_body_3d(&mut world, id, projectile_velocity * projectile_mass);
            projectile_ids.push(id);
        }

        world_loop(&mut world, frame_time);

        //draw
    }
}
