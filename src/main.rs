#![feature(portable_simd)]

use std::simd::f32x32;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d, destroy_world, get_frame_time, init_world, rigid_body_3d_position,
    rigid_body_3d_rotation, set_world_gravity, set_world_time, start_world, world_loop,
    RigidBody3D, RigidBodyType3D::Dynamic,
};

use newton_renderer::{
    init,
    renderer::models::CloneResult::{Error, InModel, InNewModel},
    Event, Keycode, Models, Scancode, Vec3f32x32,
};

use simplemath::{Quat, Vec3};

fn simd_vec3(x: f32, y: f32, z: f32) -> Vec3f32x32 {
    Vec3f32x32::new(f32x32::splat(x), f32x32::splat(y), f32x32::splat(z))
}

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

    let (_sdl, _video, mut app, mut event) = init();

    app.render_start();

    app.cam.position = simd_vec3(0.0, 12.0, 42.0);
    app.cam.look_at = simd_vec3(0.0, 12.0, 0.0);

    let plane_id = create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);
    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/chessboard.glb");

    let mut wood_ids = Vec::new();
    let mut wood_sizes = Vec::new();
    let mut pig_ids = Vec::new();
    let mut bird_ids = Vec::new();

    let wood_size = Vec3::new(6.0, 6.0, 6.0);
    let spacing = wood_size.x + 1.0;
    let pig_radius = 2.3;

    let wood_layout = [
        (-2, 0),
        (-1, 0),
        (0, 0),
        (1, 0),
        (2, 0),
        (-1, 1),
        (0, 1),
        (1, 1),
        (-1, 2),
        (1, 2),
    ];

    for (column, row) in wood_layout {
        let wood_id = create_box_rigid_body_3d(
            &mut world,
            Dynamic,
            Vec3::new(
                column as f32 * spacing,
                row as f32 * wood_size.y + wood_size.y * 0.5,
                0.0,
            ),
            Quat::IDENTITY,
            wood_size,
            29.0,
        );

        wood_ids.push(wood_id);
        wood_sizes.push(wood_size);
    }

    let pig_layout = [(-2, 1), (2, 1), (0, 2), (-1, 3), (1, 3)];

    for (column, height) in pig_layout {
        let pig_id = create_sphere_rigid_body_3d(
            &mut world,
            Dynamic,
            Vec3::new(
                column as f32 * spacing,
                height as f32 * wood_size.y + pig_radius,
                0.0,
            ),
            pig_radius,
            13.5,
        );

        pig_ids.push(pig_id);
    }

    let mut woods = vec![Models::new(&mut app)];
    woods[0].load_one_model(&app, "./models/wood.glb");

    for _ in 1..wood_ids.len() {
        let model = woods.last_mut().unwrap();

        match model.clone_model(model.len() - 1, &mut app) {
            InModel(_) => {}
            InNewModel(model) => woods.push(model),
            Error => panic!("Could not clone wood model"),
        }
    }

    let mut pigs = vec![Models::new(&mut app)];
    pigs[0].load_one_model(&app, "./models/pig.glb");

    for _ in 1..pig_ids.len() {
        let model = pigs.last_mut().unwrap();

        match model.clone_model(model.len() - 1, &mut app) {
            InModel(_) => {}
            InNewModel(model) => pigs.push(model),
            Error => panic!("Could not clone pig model"),
        }
    }

    let mut birds: Vec<Models> = Vec::new();

    let bird_origin = Vec3::new(-60.0, 1.8, 0.0);
    let mut trebuchet = Models::new(&mut app);
    trebuchet.load_one_model(&app, "./models/trebuchet.glb");
    let trebuchet_height = 7.2;
    let trebuchet_scale = (trebuchet_height * 0.5) / 0.31756267;
    set_mesh_transform(
        &mut trebuchet,
        0,
        [bird_origin.x + 5.0, trebuchet_height * 0.5, bird_origin.z],
        [0.0, std::f32::consts::FRAC_PI_2, 0.0],
        [trebuchet_scale; 3],
    );

    let bird_radius = 0.9;
    let bird_mass = 40.0;
    let defaults = (1.0_f32, 9.81_f32, 50.0_f32, 0.90_f32);
    let (mut time_scale, mut gravity, mut bird_speed, mut launch_angle) = defaults;
    let mut paused = false;
    let mut last_settings = None;
    let projectile_limit = 100;

    start_world(&mut world);

    let mut wireframe_lock = false;
    let mut is_wireframe = false;
    let mut n_lock = false;
    let mut gravity_on = true;
    app.render_end();
    let mut fps_sum = 0.0f64;
    let mut fps = String::from("--");
    let mut fps_counter = 0;
    loop {
        let frame_time = get_frame_time(&mut world);
        let frame_fps = 1.0 / f64::from(frame_time);
        if frame_fps.is_finite() {
            fps_sum += frame_fps;
            fps_counter += 1;
        }
        let fps_updated = fps_counter >= 15;
        if fps_updated {
            fps = format!("{:.0}", fps_sum / f64::from(fps_counter));
            fps_sum = 0.0;
            fps_counter = 0;
        }
        let keys = event.keyboard_state();
        if keys.is_scancode_pressed(Scancode::M) {
            if !wireframe_lock {
                is_wireframe = !is_wireframe;
                app.set_wireframe(is_wireframe);
                wireframe_lock = true;
            }
        } else {
            wireframe_lock = false;
        }
        if keys.is_scancode_pressed(Scancode::N) {
            if !n_lock {
                gravity_on = !gravity_on;
                gravity = gravity_on as u8 as f32 * 9.80665 ;
                n_lock = true;
            }
        } else {
            n_lock = false;
        }
        app.render_start();

        let keys = event.keyboard_state();
        let camera_speed = 20.0 * frame_time;

        let mut camera_x = 0.0;
        let mut camera_y = 0.0;

        if keys.is_scancode_pressed(Scancode::A) {
            camera_x -= camera_speed;
        }

        if keys.is_scancode_pressed(Scancode::D) {
            camera_x += camera_speed;
        }

        if keys.is_scancode_pressed(Scancode::W) {
            camera_y += camera_speed;
        }

        if keys.is_scancode_pressed(Scancode::S) {
            camera_y -= camera_speed;
        }

        let axis = |decrease, increase| {
            let held = |key| keys.is_scancode_pressed(key) as u8 as f32;
            (held(increase) - held(decrease)) * frame_time
        };
        time_scale = (time_scale + axis(Scancode::Q, Scancode::E)).clamp(0.05, 4.0);
        gravity = (gravity + 10.0 * axis(Scancode::F, Scancode::G)).clamp(-10.0, 50.0);
        bird_speed = (bird_speed + 25.0 * axis(Scancode::Left, Scancode::Right)).clamp(1.0, 150.0);
        launch_angle = (launch_angle + axis(Scancode::Down, Scancode::Up)).clamp(0.0, 1.5);

        app.cam.move_cam(simd_vec3(camera_x, camera_y, 0.0));

        let mut shoot = false;

        for event in event.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => {
                    destroy_world(&mut world);
                    return;
                }

                Event::KeyDown {
                    keycode: Some(Keycode::P),
                    repeat: false,
                    ..
                } => {
                    paused = !paused;
                }
                Event::KeyDown {
                    keycode: Some(Keycode::R),
                    repeat: false,
                    ..
                } => {
                    (time_scale, gravity, bird_speed, launch_angle) = defaults;
                    paused = false;
                }

                Event::KeyDown {
                    keycode: Some(Keycode::Space),
                    repeat: false,
                    ..
                } => {
                    shoot = true;
                }

                _ => {}
            }
        }

        let settings = (time_scale, gravity, bird_speed, launch_angle, paused);
        let settings_changed = last_settings != Some(settings);
        if settings_changed {
            set_world_time(&mut world, if paused { 0.0 } else { time_scale });
            set_world_gravity(&mut world, Vec3::new(0.0, -gravity, 0.0));
            last_settings = Some(settings);
        }
        if settings_changed || fps_updated {
            let status = if paused { "PAUSED" } else { "Newton" };
            let angle = launch_angle.to_degrees();
            let object_count = 2 + wood_ids.len() + pig_ids.len() + bird_ids.len();
            let title = format!(
                "{status} | {fps} FPS | {object_count} Objects | Time {time_scale:.2}x | Gravity {gravity:.2} m/s² | \
                 ←/→ Speed {bird_speed:.1} m/s | ↓/↑ Angle {angle:.1}° | P Pause | R Reset | Space Fire | M wireframe | N Gravity on/off"
            );
            app.window
                .set_title(&title)
                .expect("failed to update window title");
        }

        if shoot && bird_ids.len() < projectile_limit {
            let id = create_sphere_rigid_body_3d(
                &mut world,
                Dynamic,
                bird_origin,
                bird_radius,
                bird_mass,
            );

            let velocity = Vec3::new(
                bird_speed * launch_angle.cos(),
                bird_speed * launch_angle.sin(),
                0.0,
            );

            apply_impulse_to_rigid_body_3d(&mut world, id, velocity * bird_mass);

            bird_ids.push(id);

            if birds.is_empty() {
                let mut model = Models::new(&mut app);
                model.load_one_model(&app, "./models/bird.glb");
                birds.push(model);
            } else {
                let model = birds.last_mut().unwrap();

                match model.clone_model(model.len() - 1, &mut app) {
                    InModel(_) => {}
                    InNewModel(model) => birds.push(model),
                    Error => panic!("Could not clone bird model"),
                }
            }
        }

        world_loop(&mut world, frame_time);

        let mut body_index = 0;

        for i in 0..woods.len() {
            for j in 0..woods[i].len() {
                let body = world.get_rigid_body_3d_mut(wood_ids[body_index]).unwrap();
                let size = wood_sizes[body_index];

                set_body_mesh_transform(&mut woods[i], j, body, [size.x, size.y, size.z]);

                body_index += 1;
            }

            woods[i].draw_all(&mut app);
        }

        body_index = 0;

        for i in 0..pigs.len() {
            for j in 0..pigs[i].len() {
                let body = world.get_rigid_body_3d_mut(pig_ids[body_index]).unwrap();

                set_body_mesh_transform(&mut pigs[i], j, body, [pig_radius * 2.0; 3]);

                body_index += 1;
            }

            pigs[i].draw_all(&mut app);
        }

        body_index = 0;

        for i in 0..birds.len() {
            for j in 0..birds[i].len() {
                let body = world.get_rigid_body_3d_mut(bird_ids[body_index]).unwrap();

                set_body_mesh_transform(&mut birds[i], j, body, [bird_radius * 2.0; 3]);

                body_index += 1;
            }

            birds[i].draw_all(&mut app);
        }

        set_body_mesh_transform(
            &mut plane,
            0,
            world.get_rigid_body_3d_mut(plane_id).unwrap(),
            [500.0; 3],
        );
        trebuchet.draw(&mut app, 0);
        plane.draw(&mut app, 0);

        app.render_end();
    }
}
