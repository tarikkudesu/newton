#![feature(portable_simd)]
use std::{simd::f32x32, sync::Arc};

use newton_physics::{
    apply_impulse_to_rigid_body_3d, create_mesh_rigid_body_3d, create_plane_rigid_body_3d, destroy_world, get_frame_time, get_rigid_body_3d, init_world, rigid_body_3d_position, rigid_body_3d_rotation, rigid_body_3d_velocity, set_world_gravity, set_world_time, start_world, world_loop, RigidBody3D, RigidBodyType3D::Dynamic,
};

use simplemath::{Quat, Vec3};

use newton_renderer::{init, Event, Keycode, Models, Scancode, Vec3f32x32};

fn set_mesh_transform(models: &mut Models, mesh: u8, position: [f32; 3], rotation_xyz: [f32; 3], scale: [f32; 3]) {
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

    set_mesh_transform(models, mesh, [position.x, position.y, position.z], [x, y, z], scale);
}

fn main() {
    let mut world = init_world();
    let (_sdl, _video, mut app, mut events) = init();
    app.render_start();
    app.set_clear_color((0.1, 0.2, 0.6, 1.0));
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, 0.0, 0.0));
    set_world_time(&mut world, 0.6);

    let plan_id = create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);
    let mut plane = Models::new(&mut app);
    plane.load_one_model(&app, "./models/chessboard.glb");

    let size = 10.0;
    let mut green = [Models::new(&mut app), Models::new(&mut app)];
    let mut red = [Models::new(&mut app), Models::new(&mut app)];
    for i in 0..2 {
        green[i].load_one_model(&app, "./models/red_octagon.glb");
        red[i].load_one_model(&app, "./models/green_octagon.glb");
    }
    let vertices: Arc<Vec<Vec3>> = Arc::new(green[0].get_vertices(0).iter().map(|v| *v * size).collect());
    let ids = [Vec3::new(15.0, 30.0, 0.0), Vec3::new(-5.0, 30.0, 0.0)].map(|p| create_mesh_rigid_body_3d(&mut world, Dynamic, p, Quat::IDENTITY, vertices.clone(), 1.0));

    let mut flash = 0.0_f32;
    let mut first_gap = None;
    let mut wireframe_lock = false;
    let mut is_wireframe = false;
    app.cam.position = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(30.0), f32x32::splat(-100.0));
    app.render_end();
    let up = Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0));
    loop {
        let frame_time = get_frame_time(&mut world);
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

        let speed = if keys.is_scancode_pressed(Scancode::LShift) { 0.5 } else { 5.0 };
        let mut wanted = Vec3::new(0.0, 0.0, 0.0);
        if keys.is_scancode_pressed(Scancode::Left) { wanted.x += speed; }
        if keys.is_scancode_pressed(Scancode::Right) { wanted.x -= speed; }
        if keys.is_scancode_pressed(Scancode::Up) { wanted.y += speed; }
        if keys.is_scancode_pressed(Scancode::Down) { wanted.y -= speed; }

        let velocity = rigid_body_3d_velocity(get_rigid_body_3d(&world, ids[0]).as_ref().unwrap());
        apply_impulse_to_rigid_body_3d(&mut world, ids[0], wanted - velocity);
        if flash <= 0.0 {
            let velocity = rigid_body_3d_velocity(get_rigid_body_3d(&world, ids[1]).as_ref().unwrap());
            apply_impulse_to_rigid_body_3d(&mut world, ids[1], velocity * -1.0);
        }

        let before = rigid_body_3d_velocity(get_rigid_body_3d(&world, ids[1]).as_ref().unwrap());
        world_loop(&mut world, frame_time * 2.0);
        let after = rigid_body_3d_velocity(get_rigid_body_3d(&world, ids[1]).as_ref().unwrap());

        let a = rigid_body_3d_position(get_rigid_body_3d(&world, ids[0]).as_ref().unwrap());
        let b = rigid_body_3d_position(get_rigid_body_3d(&world, ids[1]).as_ref().unwrap());
        let delta = (a - b).abs();
        let gap = delta.x.max(delta.y).max((delta.x + delta.y) * std::f32::consts::FRAC_1_SQRT_2) - size;

        flash -= frame_time;
        if (after - before).length() > 1e-5 {
            flash = 0.3;
            first_gap.get_or_insert(gap);
        }
        let _ = app.window.set_title(&format!("gap: {:+.4} | gap at first contact: {:?}", gap, first_gap));

        let relative_mouse = events.relative_mouse_state();
        let cam_speed = f32x32::splat(frame_time * 30.0);
        app.cam.rotate(f32x32::splat(-relative_mouse.y() * frame_time * 50.0), f32x32::splat(relative_mouse.x() * frame_time * 50.0));
        if keys.is_scancode_pressed(Scancode::E) { app.cam.move_cam(up * cam_speed); }
        if keys.is_scancode_pressed(Scancode::Q) { app.cam.move_cam(up * -cam_speed); }
        if keys.is_scancode_pressed(Scancode::W) { app.cam.move_cam((app.cam.look_at - app.cam.position) * cam_speed); }
        if keys.is_scancode_pressed(Scancode::S) { app.cam.move_cam((app.cam.look_at - app.cam.position) * -cam_speed); }
        if keys.is_scancode_pressed(Scancode::A) { app.cam.move_cam((app.cam.look_at - app.cam.position).cross(&up) * -cam_speed); }
        if keys.is_scancode_pressed(Scancode::D) { app.cam.move_cam((app.cam.look_at - app.cam.position).cross(&up) * cam_speed); }

        for event in events.poll_iter() {
            match event {
                Event::Quit { .. } | Event::KeyDown { keycode: Some(Keycode::Escape), .. } => {
                    destroy_world(&mut world);
                    std::process::exit(0);
                }
                _ => {}
            }
        }

        for (i, id) in ids.into_iter().enumerate() {
            let model = if flash > 0.0 { &mut red[i] } else { &mut green[i] };
            set_body_mesh_transform(model, 0, get_rigid_body_3d(&world, id).as_ref().unwrap(), [size; 3]);
            model.draw_all(&mut app);
        }
        set_body_mesh_transform(&mut plane, 0, get_rigid_body_3d(&world, plan_id).as_ref().expect("expected the plane"), [1000.0; 3]);
        plane.draw_all(&mut app);
        app.render_end();
    }
}