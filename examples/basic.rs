#![feature(portable_simd)]
use std::simd::f32x32;

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_box_rigid_body_3d, create_plane_rigid_body_3d,
    create_sphere_rigid_body_3d, destroy_world, get_frame_time, get_rigid_body_3d, init_world,
    rigid_body_3d_dimensions, rigid_body_3d_position, rigid_body_3d_rotation, start_world,
    world_loop, RigidBody3D, RigidBodyType3D::Dynamic,
};

use newton_renderer::{
    init,
    renderer::models::CloneResult::{Error, InModel, InNewModel},
    sdl3::gpu::TextureType::Cube,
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
    let mut world = init_world();
    let (sdl, video, mut app, mut event) = init();
    app.render_start();
    app.set_clear_color((0.1, 0.1, 0.15, 1.0));
    let plane_id = create_plane_rigid_body_3d(&mut world, Vec3::Y, 0.0);
    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/plane.glb");
    let mut cubes = Vec::new();
    cubes.push(Models::new(&app));
    cubes[0].load_one_model(&app, "./models/rubiks_cube.glb");
    println!("cube aabb: {:?}", cubes[0].get_my_aabb(0));

    let mut spheres = Vec::new();
    spheres.push(Models::new(&mut app));
    let mut boxes = Vec::new();
    let mut row_base = 0.5;
    let mut cubes_scales = Vec::new();
    for (count, spacing, size) in [
        (30, 2.4, Vec3::new(1.5, 1.75, 0.9)),
        (20, 2.4, Vec3::new(1.6, 0.44, 2.35)),
        (40, 1.3, Vec3::new(1.3, 1.2, 0.74)),
        (20, 2.4, Vec3::new(1.6, 0.4, 2.35)),
        (60, 0.8, Vec3::new(0.9, 0.65, 0.52)),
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
                100.0,
            ));
            cubes_scales.push(size);
            if boxes.len() == 1 {
                set_body_mesh_transform(
                    &mut cubes[0],
                    0,
                    world
                        .get_rigid_body_3d_mut(*boxes.last().expect("expected box"))
                        .expect("expected rigid body"),
                    [size.x, size.y, size.z],
                );
            } else {
                let last_model = cubes.last_mut().expect("expected a models");

                match last_model.clone_model(last_model.len() - 1, &mut app) {
                    InModel(index) => {
                        set_body_mesh_transform(
                            last_model,
                            index,
                            world
                                .get_rigid_body_3d_mut(*boxes.last().expect("expected box"))
                                .expect("expected rigid body"),
                            [size.x, size.y, size.z],
                        );
                    }
                    InNewModel(model) => {
                        cubes.push(model);
                        let model = cubes.last_mut().expect("expected last cube model");
                        set_body_mesh_transform(
                            model,
                            0,
                            world
                                .get_rigid_body_3d_mut(*boxes.last().expect("expected box"))
                                .expect("expected rigid body"),
                            [size.x, size.y, size.z],
                        );
                    }
                    Error => {
                        println!("catched an error in model cloning")
                    }
                }
            }
        }

        row_base += size.y;
    }
    let projectile_interval = 2.0;
    let projectile_total = 1;
    let projectile_origin = Vec3::new(-7.5, 0.6, -0.25);
    let projectile_velocity = Vec3::new(15.0, 2.65, 0.0) * 10.0;
    let projectile_radius = 1.0;
    let projectile_mass = 100.0;
    let mut projectile_ids = Vec::new();
    let mut projectile_timer = 0.0;
    let mut mouse_wheel = (0.0, 0.0);
    app.render_end();

    loop {
        app.render_start();

        let frame_time = app.get_frame_time(); // get_frame_time(&mut world);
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

            if projectile_ids.len() == 1 {
                spheres[0].load_one_model(&app, "./models/common_soccer_ball.glb");

                set_body_mesh_transform(
                    &mut spheres[0],
                    0,
                    world
                        .get_rigid_body_3d_mut(*projectile_ids.last().expect("expected box"))
                        .expect("expected rigid body"),
                    [1.0; 3],
                );
                println!("sphere aabb: {:?}", spheres[0].get_my_aabb(0));
            } else {
                let last_model = spheres.last_mut().expect("expected a models");
                match last_model.clone_model(last_model.len() - 1, &mut app) {
                    InModel(index) => {
                        set_body_mesh_transform(
                            last_model,
                            index,
                            world
                                .get_rigid_body_3d_mut(
                                    *projectile_ids.last().expect("expected box"),
                                )
                                .expect("expected rigid body"),
                            [1.0; 3],
                        );
                    }
                    InNewModel(model) => {
                        spheres.push(model);
                        let model = spheres.last_mut().expect("expected last cube model");
                        set_body_mesh_transform(
                            model,
                            0,
                            world
                                .get_rigid_body_3d_mut(
                                    *projectile_ids.last().expect("expected box"),
                                )
                                .expect("expected rigid body"),
                            [1.0; 3],
                        );
                    }
                    Error => {
                        println!("catched an error in model cloning")
                    }
                }
            }
        }

        world_loop(&mut world, frame_time);

        //draw
        let mouse = event.relative_mouse_state();
        app.cam.rotate(
            f32x32::splat(mouse.y() * -frame_time * 10.0),
            f32x32::splat(mouse.x() * frame_time * 10.0),
        );

        let keys = event.keyboard_state();
        if keys.is_scancode_pressed(Scancode::E) {
            app.cam.move_cam(
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                    * f32x32::splat(frame_time * 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::Q) {
            app.cam.move_cam(
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                    * -f32x32::splat(frame_time * 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::W) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * f32x32::splat(frame_time * 30.0));
        }
        if keys.is_scancode_pressed(Scancode::S) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * -f32x32::splat(frame_time * 30.0));
        }
        if keys.is_scancode_pressed(Scancode::A) {
            app.cam.move_cam(
                (app.cam.look_at - app.cam.position).cross(&Vec3f32x32::new(
                    f32x32::splat(0.0),
                    f32x32::splat(1.0),
                    f32x32::splat(0.0),
                )) * -f32x32::splat(frame_time * 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::D) {
            app.cam.move_cam(
                (app.cam.look_at - app.cam.position).cross(&Vec3f32x32::new(
                    f32x32::splat(0.0),
                    f32x32::splat(1.0),
                    f32x32::splat(0.0),
                )) * f32x32::splat(frame_time * 30.0),
            );
        }
        for event in event.poll_iter() {
            match event {
                Event::MouseWheel {
                    x, y, direction, ..
                } => {
                    mouse_wheel = (x, y);
                }

                Event::Quit { .. } => {
                    destroy_world(&mut world);
                    std::process::exit(0);
                }
                Event::KeyDown { keycode, .. } => match keycode {
                    Some(Keycode::Escape) => {
                        destroy_world(&mut world);
                        std::process::exit(0);
                    }
                    _ => {}
                },
                _ => {}
            }
        }

        for i in 0..cubes.len() {
            let models_len = cubes[i].len();
            for j in 0..models_len {
                set_body_mesh_transform(
                    &mut cubes[i],
                    j,
                    world
                        .get_rigid_body_3d_mut(boxes[i as usize * 32 + j as usize])
                        .expect("expected rigid body"),
                    [
                        (1.0 / 5.9) * cubes_scales[i as usize * 32 + j as usize].x,
                        (1.0 / 5.9) * cubes_scales[i as usize * 32 + j as usize].y,
                        (1.0 / 5.9) * cubes_scales[i as usize * 32 + j as usize].z,
                    ],
                );
            }
            cubes[i].draw_all(&mut app);
        }

        for i in 0..spheres.len() {
            let models_len = spheres[i].len();
            for j in 0..models_len {
                set_body_mesh_transform(
                    &mut spheres[i],
                    j,
                    world
                        .get_rigid_body_3d_mut(projectile_ids[i as usize * 32 + j as usize])
                        .expect("expected rigid body"),
                    [1.0 / (65.74591), 1.0 / (65.80328), 1.0 / (65.745926)],
                );
                spheres[i].draw_all(&mut app);
            }
        }
        set_body_mesh_transform(
            &mut plane,
            0,
            world
                .get_rigid_body_3d_mut(plane_id)
                .expect("expected rigid body"),
            [100.0, 100.0, 100.0],
        );
        plane.draw(&mut app, 0);

        app.render_end();
    }
}
