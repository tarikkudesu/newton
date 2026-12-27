use newton_renderer::{init, Event, Keycode, Models};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (_sdl, _video, mut renderer, mut events) = init();
    renderer.window.set_title("Newton renderer demo")?;

    let mut models = Models::new(&renderer);
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/models/rubiks_cube.glb");
    let cube = models.load_one_model(&renderer, path);
    if cube == u8::MAX {
        return Err("all 32 model slots are full".into());
    }

    set_mesh_transform(
        &mut models,
        cube,
        [2.0, 3.0, 0.0],
        [0.0, 30.0_f32.to_radians(), 0.0],
        [0.75, 1.0, 0.75],
    );

    let mut size = renderer.window.size();
    'running: loop {
        for event in events.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => break 'running,
                _ => {}
            }
        }

        let (width, height) = renderer.window.size();
        if width == 0 || height == 0 {
            continue;
        }
        if (width, height) != size {
            renderer.resize(width, height);
            size = (width, height);
        }

        renderer.render_start();
        if renderer.render_pass.is_some() {
            models.draw(&mut renderer, cube);
            renderer.render_end();
        }
    }

    Ok(())
}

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
