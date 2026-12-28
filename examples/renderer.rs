use macroquad::prelude as mq;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d, get_rigid_body_3d, init_world, rigid_body_3d_dimensions,
    rigid_body_3d_position, rigid_body_3d_rotation, start_world, world_loop, RigidBody3D,
    RigidBodyType3D::Dynamic,
};

use simplemath::{Vec3, Quat};

fn to_mq(v: Vec3) -> mq::Vec3 {
    mq::vec3(v.x, v.y, v.z)
}

fn draw_box_body(body: &RigidBody3D) {
    let position = to_mq(rigid_body_3d_position(body));
    let size = to_mq(rigid_body_3d_dimensions(body));
    let rotation = rigid_body_3d_rotation(body);
    let rotation = mq::Quat::from_xyzw(rotation.x, rotation.y, rotation.z, rotation.w);
    let transform = mq::Mat4::from_rotation_translation(rotation, position);

    let gl = unsafe { mq::get_internal_gl() };
    gl.quad_gl.push_model_matrix(transform);
    mq::draw_cube(mq::Vec3::ZERO, size, None, mq::ORANGE);
    mq::draw_cube_wires(mq::Vec3::ZERO, size, mq::BLACK);
    gl.quad_gl.pop_model_matrix();
}

#[macroquad::main("Newton block fort")]
async fn main() {
    let mut world = init_world();
    create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);

    let mut boxes = Vec::new();
    let mut row_base = 0.0;
    for (count, spacing, size) in [
        (10, 2.4, Vec3::new(1.5, 1.75, 0.9)),
        (10, 2.4, Vec3::new(1.6, 0.44, 2.35)),
        (10, 1.3, Vec3::new(1.3, 1.2, 0.74)),
        (10, 2.4, Vec3::new(1.6, 0.4, 2.35)),
        (10, 2.5, Vec3::new(5.0, 5.0, 5.0)),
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
                200.0,
            ));
        }
        row_base += size.y;
    }

    let projectile_interval = 1.0;
    let projectile_total = 50;
    let projectile_origin = Vec3::new(-7.5, 0.6, -0.25);
    let projectile_velocity = Vec3::new(15.0, 5.65, 0.0);
    let projectile_radius = 0.6;
    let projectile_mass = 100.0;
    let mut projectile_ids = Vec::new();
    let mut projectile_timer = 0.0;

    let target = mq::vec3(-1.6, 2.0, 0.0);
    let mut yaw = 1.8_f32;
    let mut pitch = 0.27_f32;
    let mut distance = 17.0_f32;
    let mut last_mouse = mq::mouse_position();

    loop {
        let frame_time = mq::get_frame_time();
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
            println!("{}", projectile_ids.len());
            apply_impulse_to_rigid_body_3d(&mut world, id, projectile_velocity * projectile_mass);
            projectile_ids.push(id);
        }

        world_loop(&mut world, frame_time);

        mq::clear_background(mq::Color::new(0.1, 0.1, 0.15, 1.0));

        let mouse = mq::mouse_position();
        if mq::is_mouse_button_down(mq::MouseButton::Left) {
            yaw += (mouse.0 - last_mouse.0) * 0.005;
            pitch = (pitch + (mouse.1 - last_mouse.1) * 0.005).clamp(-1.5, 1.5);
        }
        last_mouse = mouse;
        let (_, wheel_y) = mq::mouse_wheel();
        if wheel_y != 0.0 {
            distance = (distance - wheel_y.signum() * 0.8).clamp(2.0, 40.0);
        }

        let position = target
            + mq::vec3(
                pitch.cos() * yaw.cos(),
                pitch.sin(),
                pitch.cos() * yaw.sin(),
            ) * distance;
        mq::set_camera(&mq::Camera3D {
            position,
            target,
            up: mq::Vec3::Y,
            ..Default::default()
        });

        for &id in &boxes {
            if let Some(body) = get_rigid_body_3d(&world, id) {
                draw_box_body(body);
            }
        }

        for &id in &projectile_ids {
            if let Some(body) = get_rigid_body_3d(&world, id) {
                let position = to_mq(rigid_body_3d_position(body));
                mq::draw_sphere(position, projectile_radius, None, mq::SKYBLUE);
            }
        }

        mq::next_frame().await;
    }
}
