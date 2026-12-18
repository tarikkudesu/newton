use macroquad::prelude as mq;
use macroquad::prelude::*;

use newton::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_joint_3d,
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, get_rigid_body_3d,
    init_world, rigid_body_3d_dimensions, rigid_body_3d_position, rigid_body_3d_rotation,
    set_world_gravity, set_world_time, start_world, world_loop, Quat, RigidBody3D,
    RigidBodyType3D::Dynamic, RigidBodyType3D::Static, Vec3, World,
};

fn to_mq(v: Vec3) -> mq::Vec3 {
    mq::vec3(v.x, v.y, v.z)
}

fn to_mq_quat(q: Quat) -> mq::Quat {
    mq::Quat::from_xyzw(q.x, q.y, q.z, q.w)
}

fn draw_box_body(body: &RigidBody3D) {
    let position = to_mq(rigid_body_3d_position(body));
    let rotation = to_mq_quat(rigid_body_3d_rotation(body));
    let size = to_mq(rigid_body_3d_dimensions(body));
    let transform = mq::Mat4::from_rotation_translation(rotation, position);

    let gl = unsafe { mq::get_internal_gl() };
    gl.quad_gl.push_model_matrix(transform);
    mq::draw_cube(mq::Vec3::ZERO, size, None, mq::ORANGE);
    mq::draw_cube_wires(mq::Vec3::ZERO, size, mq::BLACK);
    gl.quad_gl.pop_model_matrix();
}

fn draw_projectile(body: &RigidBody3D) {
    let position = to_mq(rigid_body_3d_position(body));
    let size = to_mq(rigid_body_3d_dimensions(body));
    mq::draw_sphere(position, size.x * 0.5, None, mq::SKYBLUE);
}

#[macroquad::main("Newton hanging cubes")]
async fn main() {
    let target = vec3(0.0, 6.0, 0.0);
    let mut yaw = 0.8_f32;
    let mut pitch = 0.3_f32;
    let mut distance = 15.0_f32;
    let mut last_mouse = mouse_position();


    let mut world: World = init_world();
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    set_world_time(&mut world, 1.0);

    let mut box_object_ids: Vec<usize> = Vec::new();

    create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);

    let bar_y = 10.0_f32;
    let spacing = 1.2_f32;
    let cube_size = Vec3::splat(0.8);

    let bar = create_box_rigid_body_3d(&mut world, Static, Vec3::new(0.0, bar_y, 0.0), Quat::IDENTITY, Vec3::new(7.0, 0.3, 0.3), 1.0);
    box_object_ids.push(bar);
    
    let x0 = (0.0 - 2.0) * spacing;
    let x1 = (1.0 - 2.0) * spacing;
    let x2 = (2.0 - 2.0) * spacing;
    let x3 = (3.0 - 2.0) * spacing;
    let x4 = (4.0 - 2.0) * spacing;
    let c00 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x0, bar_y - 1.0, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c01 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x0, bar_y - 1.0 - spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c02 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x0, bar_y - 1.0 - 2.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c03 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x0, bar_y - 1.0 - 3.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c10 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x1, bar_y - 1.0, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c11 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x1, bar_y - 1.0 - spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c12 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x1, bar_y - 1.0 - 2.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c13 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x1, bar_y - 1.0 - 3.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c20 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x2, bar_y - 1.0, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c21 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x2, bar_y - 1.0 - spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c22 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x2, bar_y - 1.0 - 2.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c23 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x2, bar_y - 1.0 - 3.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c30 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x3, bar_y - 1.0, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c31 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x3, bar_y - 1.0 - spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c32 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x3, bar_y - 1.0 - 2.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c33 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x3, bar_y - 1.0 - 3.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c40 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x4, bar_y - 1.0, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c41 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x4, bar_y - 1.0 - spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c42 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x4, bar_y - 1.0 - 2.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);
    let c43 = create_box_rigid_body_3d(&mut world, Dynamic, Vec3::new(x4, bar_y - 1.0 - 3.0 * spacing, 0.0), Quat::IDENTITY, cube_size, 1.0);

    box_object_ids.push(c00); box_object_ids.push(c01); box_object_ids.push(c02); box_object_ids.push(c03);
    box_object_ids.push(c10); box_object_ids.push(c11); box_object_ids.push(c12); box_object_ids.push(c13);
    box_object_ids.push(c20); box_object_ids.push(c21); box_object_ids.push(c22); box_object_ids.push(c23);
    box_object_ids.push(c30); box_object_ids.push(c31); box_object_ids.push(c32); box_object_ids.push(c33);
    box_object_ids.push(c40); box_object_ids.push(c41); box_object_ids.push(c42); box_object_ids.push(c43);

    create_joint_3d(&mut world, bar, c00, Vec3::new(x0, bar_y - 0.5, 0.0));
    create_joint_3d(&mut world, c00, c01, Vec3::new(x0, bar_y - 1.0 - spacing / 2.0, 0.0));
    create_joint_3d(&mut world, c01, c02, Vec3::new(x0, bar_y - 1.0 - 1.5 * spacing, 0.0));
    create_joint_3d(&mut world, c02, c03, Vec3::new(x0, bar_y - 1.0 - 2.5 * spacing, 0.0));
    create_joint_3d(&mut world, bar, c10, Vec3::new(x1, bar_y - 0.5, 0.0));
    create_joint_3d(&mut world, c10, c11, Vec3::new(x1, bar_y - 1.0 - spacing / 2.0, 0.0));
    create_joint_3d(&mut world, c11, c12, Vec3::new(x1, bar_y - 1.0 - 1.5 * spacing, 0.0));
    create_joint_3d(&mut world, c12, c13, Vec3::new(x1, bar_y - 1.0 - 2.5 * spacing, 0.0));
    create_joint_3d(&mut world, bar, c20, Vec3::new(x2, bar_y - 0.5, 0.0));
    create_joint_3d(&mut world, c20, c21, Vec3::new(x2, bar_y - 1.0 - spacing / 2.0, 0.0));
    create_joint_3d(&mut world, c21, c22, Vec3::new(x2, bar_y - 1.0 - 1.5 * spacing, 0.0));
    create_joint_3d(&mut world, c22, c23, Vec3::new(x2, bar_y - 1.0 - 2.5 * spacing, 0.0));
    create_joint_3d(&mut world, bar, c30, Vec3::new(x3, bar_y - 0.5, 0.0));
    create_joint_3d(&mut world, c30, c31, Vec3::new(x3, bar_y - 1.0 - spacing / 2.0, 0.0));
    create_joint_3d(&mut world, c31, c32, Vec3::new(x3, bar_y - 1.0 - 1.5 * spacing, 0.0));
    create_joint_3d(&mut world, c32, c33, Vec3::new(x3, bar_y - 1.0 - 2.5 * spacing, 0.0));
    create_joint_3d(&mut world, bar, c40, Vec3::new(x4, bar_y - 0.5, 0.0));
    create_joint_3d(&mut world, c40, c41, Vec3::new(x4, bar_y - 1.0 - spacing / 2.0, 0.0));
    create_joint_3d(&mut world, c41, c42, Vec3::new(x4, bar_y - 1.0 - 1.5 * spacing, 0.0));
    create_joint_3d(&mut world, c42, c43, Vec3::new(x4, bar_y - 1.0 - 2.5 * spacing, 0.0));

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
        let frame_time = get_frame_time();

        projectile_timer += frame_time;
        if projectile_timer >= projectile_interval && projectiles_fired < projectile_total {
            projectile_timer = 0.0;
            let id = create_sphere_rigid_body_3d(&mut world, Dynamic, projectile_origin, projectile_radius, projectile_mass);
            projectile_ids.push(id);
            let impulse = projectile_direction * projectile_speed * projectile_mass;
            apply_impulse_to_rigid_body_3d(&mut world, id, impulse);
            projectiles_fired += 1;
        }

        world_loop(&mut world, frame_time);

        clear_background(Color::new(0.1, 0.1, 0.15, 1.0));
        let mouse = mouse_position();
        let dx = mouse.0 - last_mouse.0;
        let dy = mouse.1 - last_mouse.1;
        last_mouse = mouse;
        if is_mouse_button_down(MouseButton::Left) {
            yaw += dx * 0.005;
            pitch += dy * 0.005;
            pitch = pitch.clamp(-1.5, 1.5);
        }
        let (_, wheel_y) = mouse_wheel();
        if wheel_y != 0.0 {
            distance -= wheel_y.signum() * 0.8;
            distance = distance.clamp(2.0, 40.0);
        }
        let camera_position = target
            + vec3(
                pitch.cos() * yaw.cos(),
                pitch.sin(),
                pitch.cos() * yaw.sin(),
            ) * distance;
        set_camera(&Camera3D {
            position: camera_position,
            target,
            up: vec3(0.0, 1.0, 0.0),
            ..Default::default()
        });

        for id in &box_object_ids {
            if let Some(body) = get_rigid_body_3d(&world, *id) {
                draw_box_body(body);
            }
        }

        for id in &projectile_ids {
            if let Some(body) = get_rigid_body_3d(&world, *id) {
                draw_projectile(body);
            }
        }

        next_frame().await;
    }
}
