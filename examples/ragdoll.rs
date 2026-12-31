#![feature(portable_simd)]
use std::simd::f32x32;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_joint_3d,
    create_plane_rigid_body_3d, create_sphere_rigid_body_3d, destroy_world, get_frame_time,
    get_rigid_body_3d, init_world, rigid_body_3d_dimensions, rigid_body_3d_position,
    rigid_body_3d_rotation, set_world_gravity, set_world_time, start_world, world_loop,
    RigidBody3D,
    RigidBodyType3D::{Dynamic, Static},
    World,
};

use newton_renderer::{
    init,
    renderer::models::CloneResult::{InModel, InNewModel},
    Event, Keycode, Models, Scancode, Vec3f32x32,
};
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

    let mut box_object_ids: Vec<(usize, [f32; 3])> = Vec::new();
    let mut boxes = Vec::new();

    boxes.push(Models::new(&mut app));
    let mut spheres = vec![Models::new(&mut app)];

    let plane_id = create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);
    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/chessboard.glb");

    let bar_y = 10.0_f32;
    let spacing = 1.2_f32;
    let cube_size = Vec3::splat(0.8);

    let bar = (
        create_box_rigid_body_3d(
            &mut world,
            Static,
            Vec3::new(0.0, bar_y, 0.0),
            Quat::IDENTITY,
            Vec3::new(7.0, 0.3, 0.3),
            1.0,
        ),
        [7.0, 0.3, 0.3],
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
        2.0,
    );
    let c01 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c02 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c03 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x0, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c10 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c11 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c12 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c13 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x1, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c20 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c21 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c22 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c23 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x2, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c30 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c31 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c32 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c33 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x3, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c40 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c41 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c42 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - 2.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );
    let c43 = create_box_rigid_body_3d(
        &mut world,
        Dynamic,
        Vec3::new(x4, bar_y - 1.0 - 3.0 * spacing, 0.0),
        Quat::IDENTITY,
        cube_size,
        2.0,
    );

    box_object_ids.push((c00, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c01, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c02, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c03, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c10, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c11, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c12, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c13, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c20, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c21, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c22, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c23, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c30, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c31, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c32, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c33, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c40, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c41, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c42, [cube_size.x, cube_size.y, cube_size.z]));
    box_object_ids.push((c43, [cube_size.x, cube_size.y, cube_size.z]));

    for i in 0..box_object_ids.len() {
        if i == 0 {
            boxes[0].load_one_model(&app, "./models/cubie.glb");
            continue;
        }
        let len = boxes.last_mut().expect("expected at least one model").len();
        match boxes
            .last_mut()
            .expect("expected at least one model")
            .clone_model(len - 1, &mut app)
        {
            InModel(index) => {}
            InNewModel(model) => {
                boxes.push(model);
            }
            _ => {
                eprintln!("catched error: out of index range");
                std::process::exit(0);
            }
        }
    }

    create_joint_3d(&mut world, bar.0, c00, Vec3::new(x0, bar_y - 0.5, 0.0));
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
    create_joint_3d(&mut world, bar.0, c10, Vec3::new(x1, bar_y - 0.5, 0.0));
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
    create_joint_3d(&mut world, bar.0, c20, Vec3::new(x2, bar_y - 0.5, 0.0));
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
    create_joint_3d(&mut world, bar.0, c30, Vec3::new(x3, bar_y - 0.5, 0.0));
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
    create_joint_3d(&mut world, bar.0, c40, Vec3::new(x4, bar_y - 0.5, 0.0));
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

    let projectile_total = 20;
    let projectile_mass = 2.0_f32;
    let projectile_speed = 100.0_f32;
    let projectile_radius = 1.0_f32;
    let projectile_interval = 3.0_f32;
    let projectile_origin = Vec3::new(2.0, 7.0, 6.0);
    let projectile_target = Vec3::new(-2.0, 7.0, -6.0);
    let projectile_direction = (projectile_target - projectile_origin).normalize();
    let mut projectile_ids: Vec<usize> = Vec::new();
    let mut projectile_timer = 0.0_f32;
    let mut projectiles_fired = 0;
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
            app.window
                .set_title(&format!("ft_newton: fps({})", fps as i32));
            fps = 0.0;
            fps_counter = 0;
        }

        if (1.0f64 / frame_time as f64).is_finite() {
            fps += 1.0f64 / frame_time as f64;
            fps_counter += 1;
        }
        let keys = events.keyboard_state();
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

            if projectile_ids.len() == 1 {
                spheres[0].load_one_model(&app, "./models/sphere.glb");
            } else {
                let model = spheres.last_mut().unwrap();

                match model.clone_model(model.len() - 1, &mut app) {
                    InModel(index) => {}
                    InNewModel(model) => {
                        spheres.push(model);
                    }
                    _ => {}
                }
            }

            projectiles_fired += 1;
        }

        world_loop(&mut world, frame_time);
        let relative_mouse = events.relative_mouse_state();
        let speed = f32x32::splat(frame_time * 30.0);

        app.cam.rotate(
            f32x32::splat(-relative_mouse.y() * frame_time * 30.0),
            f32x32::splat(relative_mouse.x() * frame_time * 30.0),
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

        // draw objects
        for i in 0..spheres.len() {
            for j in 0..spheres[i].len() {
                let index = i * 32 + j as usize;
                let body = world.get_rigid_body_3d_mut(projectile_ids[index]).unwrap();

                set_body_mesh_transform(&mut spheres[i], j, body, [projectile_radius * 2.0; 3]);
            }
            spheres[i].draw_all(&mut app);
        }

        for i in 0..boxes.len() {
            let len = boxes[i].len();
            for j in 0..len {
                set_body_mesh_transform(
                    &mut boxes[i],
                    j,
                    get_rigid_body_3d(&world, box_object_ids[i * 32 + j as usize].0)
                        .expect("expected rigid body"),
                    box_object_ids[i * 32 + j as usize].1,
                );
            }
            boxes[i].draw_all(&mut app);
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
