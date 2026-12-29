#![feature(portable_simd)]
use std::simd::f32x32;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_mesh_rigid_body_3d, create_plane_rigid_body_3d,
    destroy_world, get_frame_time, get_rigid_body_3d, init_world, rigid_body_3d_position,
    rigid_body_3d_rotation, set_world_gravity, set_world_time, start_world, world_loop,
    RigidBody3D, RigidBodyType3D::Dynamic,
};

use simplemath::{Quat, Vec3};

use newton_renderer::{
    init,
    renderer::models::CloneResult::{InModel, InNewModel},
    Event, Keycode, Models, Scancode, Vec3f32x32,
};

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
    let (sdl, video, mut app, mut events) = init();
    app.render_start();
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    set_world_time(&mut world, 0.6);

    let plan_id = create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);
    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/chessboard.glb");
    let mut buildings = vec![Models::new(&mut app)];
    let mut buildings_ids = Vec::new();
    let mut humanoid = vec![Models::new(&mut app)];
    let mut humanoid_ids = Vec::new();

    for (file, size, position, mass) in [
        ("models/humanoid.glb", 1.0, Vec3::new(0.0, 23.0, 0.0), 80.0),
        (
            "models/building.glb",
            0.05,
            Vec3::new(2.0, 0.0, 0.0),
            12080.0,
        ),
        (
            "models/building.glb",
            0.05,
            Vec3::new(-2.0, 0.0, 0.0),
            12080.0,
        ),
    ] {
        if file == "models/humanoid.glb" {
            humanoid[0].load_one_model(&app, file);
            let vertices = humanoid[0]
                .get_vertices(humanoid[0].len() - 1)
                .iter()
                .map(|v| *v * size)
                .collect();
            humanoid_ids.push((
                create_mesh_rigid_body_3d(
                    &mut world,
                    Dynamic,
                    position,
                    Quat::IDENTITY,
                    vertices,
                    mass,
                ),
                size,
            ));
        } else {
            buildings[0].load_one_model(&app, file);
            let vertices = buildings[0]
                .get_vertices(buildings[0].len() - 1)
                .iter()
                .map(|v| *v * size)
                .collect();
            buildings_ids.push((
                create_mesh_rigid_body_3d(
                    &mut world,
                    Dynamic,
                    position,
                    Quat::IDENTITY,
                    vertices,
                    20.0,
                ),
                size,
            ));
        }
    }

    let projectile_mass = 40.0_f32;
    let projectile_speed = 100.0_f32;
    let projectile_interval = 1.0_f32;
    let projectile_size = 1.0;
    let projectile_origin = Vec3::new(0.0, 5.0, -600.0);
    let projectile_target = Vec3::new(0.0, 5.0, 600.0);
    let projectile_direction = (projectile_target - projectile_origin).normalize();
    let mut projectile_timer = 0.0_f32;
    let up = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0));
    let mut projectile_num = 0;
    let projectile_max = 30;
    app.render_end();
    loop {
        app.render_start();
        let frame_time = get_frame_time(&mut world);

        projectile_timer += frame_time;
        if projectile_num < projectile_max && projectile_timer >= projectile_interval {
            projectile_timer = 0.0;
            let vertices = humanoid[0]
                .get_vertices(0)
                .iter()
                .map(|v| *v * projectile_size)
                .collect();
            let humanoid_last_index = humanoid
                .last()
                .expect("expected at least one humanoid model")
                .len();
            match humanoid
                .last_mut()
                .expect("expected at least one model")
                .clone_model(humanoid_last_index as u8 - 1, &mut app)
            {
                InModel(index) => {}
                InNewModel(model) => {
                    humanoid.push(model);
                }
                _ => {
                    eprint!("erro: out of index in model");
                    std::process::exit(0)
                }
            }
            humanoid_ids.push((
                create_mesh_rigid_body_3d(
                    &mut world,
                    Dynamic,
                    Vec3::new(0.0, 50.0, -30.0),
                    Quat::IDENTITY,
                    vertices,
                    projectile_mass,
                ),
                projectile_size,
            ));
            let impulse = projectile_direction * projectile_speed * projectile_mass;
            apply_impulse_to_rigid_body_3d(
                &mut world,
                humanoid_ids
                    .last()
                    .expect("expected at least one humanoid id")
                    .0,
                impulse,
            );
            projectile_num = projectile_num + 1;
        }

        world_loop(&mut world, frame_time);
        let keys = events.keyboard_state();
        let relative_mouse = events.relative_mouse_state();
        let speed = f32x32::splat(frame_time * 100.0);
        app.cam.rotate(
            f32x32::splat(-relative_mouse.y()) * speed,
            f32x32::splat(relative_mouse.x()) * speed,
        );
        if keys.is_scancode_pressed(Scancode::E) {
            app.cam.move_cam(up * speed);
        }

        if keys.is_scancode_pressed(Scancode::Q) {
            app.cam.move_cam(up * -speed);
        }

        if keys.is_scancode_pressed(Scancode::W) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * speed);
        }

        if keys.is_scancode_pressed(Scancode::S) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * -speed);
        }

        if keys.is_scancode_pressed(Scancode::A) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position).cross(&up) * -speed);
        }

        if keys.is_scancode_pressed(Scancode::D) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position).cross(&up) * speed);
        }

        for event in events.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => {
                    destroy_world(&mut world);
                    std::process::exit(0);
                }
                _ => {}
            }
        }

        for index in 0..buildings.len() {
            for i in 0..buildings[index].len() {
                set_body_mesh_transform(
                    &mut buildings[index],
                    i,
                    get_rigid_body_3d(&world, buildings_ids[i as usize].0)
                        .as_ref()
                        .expect("expected the plane"),
                    [buildings_ids[i as usize].1; 3],
                );
            }
            buildings[index].draw_all(&mut app);
        }
        for index in 0..humanoid.len() {
            for i in 0..humanoid[index].len() {
                set_body_mesh_transform(
                    &mut humanoid[index],
                    i,
                    get_rigid_body_3d(&world, humanoid_ids[i as usize].0)
                        .as_ref()
                        .expect("expected the plane"),
                    [humanoid_ids[i as usize].1; 3],
                );
            }
            humanoid[index].draw_all(&mut app);
        }
        set_body_mesh_transform(
            &mut plane,
            0,
            get_rigid_body_3d(&world, plan_id)
                .as_ref()
                .expect("expected the plane"),
            [10000.0; 3],
        );
        plane.draw_all(&mut app);
        app.render_end();
    }
}
