#![feature(portable_simd)]

use std::simd::f32x32;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d, destroy_world, get_frame_time, init_world, rigid_body_3d_position,
    rigid_body_3d_rotation, set_world_gravity, start_world, world_loop, RigidBody3D,
    RigidBodyType3D::Dynamic,
};

use newton_renderer::{
    init,
    renderer::models::CloneResult::{Error, InModel, InNewModel},
    Event, Keycode, Models, Scancode, Vec3f32x32,
};

use simplemath::{Quat, Vec3};

fn set_mesh_transform(
    models: &mut Models,
    mesh: u8,
    position: [f32; 3],
    rotation: [f32; 3],
    scale: [f32; 3],
) {
    let lane = mesh as usize;

    models.positions.x_mut()[lane] = position[0];
    models.positions.y_mut()[lane] = position[1];
    models.positions.z_mut()[lane] = position[2];

    models.rotation.x_mut()[lane] = rotation[0];
    models.rotation.y_mut()[lane] = rotation[1];
    models.rotation.z_mut()[lane] = rotation[2];

    models.scal.x_mut()[lane] = scale[0];
    models.scal.y_mut()[lane] = scale[1];
    models.scal.z_mut()[lane] = scale[2];
}

fn set_body_mesh_transform(models: &mut Models, mesh: u8, body: &RigidBody3D, scale: [f32; 3]) {
    let position = rigid_body_3d_position(body);
    let q = rigid_body_3d_rotation(body);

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
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    let (_sdl, _video, mut app, mut event) = init();

    app.render_start();
    app.set_clear_color((0.1, 0.1, 0.15, 1.0));

    let plane_id = create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);

    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/chessboard.glb");

    let mut cubes = vec![Models::new(&app)];
    cubes[0].load_one_model(&app, "./models/cubie.glb");

    let mut spheres = vec![Models::new(&mut app)];
    let mut boxes = Vec::new();
    let mut cube_scales = Vec::new();
    let mut row_base = 0.0;

    let x_count = 5; // boxes along x
    let x_spacing = 2.4;
    let x_start = 3.5;

    for (count, spacing, size) in [
        (10, 2.4, Vec3::new(1.0, 1.0, 1.0)),
        (8, 2.4, Vec3::new(1.0, 1.0, 1.0)),
        (5, 1.3, Vec3::new(1.0, 1.0, 1.0)),
        (7, 2.4, Vec3::new(1.0, 1.0, 1.0)),
        (9, 2.5, Vec3::new(1.0, 1.0, 1.0)),
    ] {
        let y = row_base + size.y * 0.5;

        for x_index in 0..x_count {
            let x = x_start + x_index as f32 * x_spacing;

            for index in 0..count {
                let z = (index as f32 - (count - 1) as f32 * 0.5) * spacing;

                let id = create_box_rigid_body_3d(
                    &mut world,
                    Dynamic,
                    Vec3::new(x, y, z),
                    Quat::IDENTITY,
                    size,
                    200.0,
                );

                boxes.push(id);
                cube_scales.push(size);

                let body = world.get_rigid_body_3d_mut(id).unwrap();
                let scale = [size.x, size.y, size.z];

                if boxes.len() == 1 {
                    set_body_mesh_transform(&mut cubes[0], 0, body, scale);
                } else {
                    let model = cubes.last_mut().unwrap();

                    match model.clone_model(model.len() - 1, &mut app) {
                        InModel(index) => {
                            set_body_mesh_transform(model, index, body, scale);
                        }
                        InNewModel(mut model) => {
                            set_body_mesh_transform(&mut model, 0, body, scale);
                            cubes.push(model);
                        }
                        Error => {}
                    }
                }
            }
        }

        row_base += size.y;
    }

    let projectile_interval = 1.0;
    let projectile_total = 50;
    let projectile_origin = Vec3::new(-7.5, 0.2, -0.25);
    let projectile_velocity = Vec3::new(15.0, 0.2, 0.0) * 10.0;
    let projectile_radius = 0.6;
    let projectile_mass = 100.0;

    let mut projectile_ids = Vec::new();
    let mut projectile_timer = 0.0;

    let up = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0));
    let mut wireframe_lock = false;
    let mut is_wireframe = false;
    app.render_end();
    let mut fps = 0.0f64;
    let mut fps_counter = 0;
    loop {
        let frame_time = get_frame_time(&mut world);
        if fps_counter >= 15 {
            fps /= 15.0;
            let _= app.window.set_title(&format!("ft_newton: fps({})", fps as i32));
            fps = 0.0;
            fps_counter = 0;
        }

        if (1.0f64 / frame_time as f64).is_finite() {
            fps += 1.0f64 / frame_time as f64;
            fps_counter += 1;
        }
        let keys = event.keyboard_state();
        if keys.is_scancode_pressed(Scancode::P) {
            if !wireframe_lock {
                is_wireframe = !is_wireframe;
                app.set_wireframe(is_wireframe);
                wireframe_lock = true;
            }
        } else {
            wireframe_lock = false;
        }

        app.render_start();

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

            let body = world.get_rigid_body_3d_mut(id).unwrap();

            if projectile_ids.len() == 1 {
                spheres[0].load_one_model(&app, "./models/sphere.glb");

                set_body_mesh_transform(&mut spheres[0], 0, body, [1.0; 3]);
            } else {
                let model = spheres.last_mut().unwrap();

                match model.clone_model(model.len() - 1, &mut app) {
                    InModel(index) => {
                        set_body_mesh_transform(model, index, body, [1.0; 3]);
                    }
                    InNewModel(mut model) => {
                        set_body_mesh_transform(&mut model, 0, body, [1.0; 3]);
                        spheres.push(model);
                    }
                    Error => {}
                }
            }
        }

        world_loop(&mut world, 1.0 / 120.0);

        let relative_mouse = event.relative_mouse_state();
        let speed = f32x32::splat(frame_time * 30.0);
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

        for event in event.poll_iter() {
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

        for i in 0..cubes.len() {
            for j in 0..cubes[i].len() {
                let index = i * 32 + j as usize;
                let body = world.get_rigid_body_3d_mut(boxes[index]).unwrap();

                let scale = cube_scales[index];

                set_body_mesh_transform(&mut cubes[i], j, body, [scale.x, scale.y, scale.z]);
            }

            cubes[i].draw_all(&mut app);
        }

        for i in 0..spheres.len() {
            for j in 0..spheres[i].len() {
                let index = i * 32 + j as usize;
                let body = world.get_rigid_body_3d_mut(projectile_ids[index]).unwrap();

                set_body_mesh_transform(&mut spheres[i], j, body, [projectile_radius * 2.0; 3]);
            }
            spheres[i].draw_all(&mut app);
        }

        set_body_mesh_transform(
            &mut plane,
            0,
            world.get_rigid_body_3d_mut(plane_id).unwrap(),
            [1000.0; 3],
        );

        plane.draw(&mut app, 0);

        app.render_end();
    }
}
