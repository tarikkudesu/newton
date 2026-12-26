use std::fs::File;
use std::io::{self, BufRead, BufReader};
use std::path::Path;

use macroquad::prelude as mq;
use macroquad::prelude::*;

use newton::{
    apply_impulse_to_rigid_body_3d, create_mesh_rigid_body_3d, create_plane_rigid_body_3d,
    get_rigid_body_3d, init_world, load_obj_vertices, rigid_body_3d_position,
    rigid_body_3d_rotation, set_world_gravity, set_world_time, start_world, world_loop, Quat,
    RigidBody3D, RigidBodyType3D::Dynamic, Vec3,
};

fn to_mq(v: Vec3) -> mq::Vec3 {
    mq::vec3(v.x, v.y, v.z)
}

fn to_mq_quat(q: Quat) -> mq::Quat {
    mq::Quat::from_xyzw(q.x, q.y, q.z, q.w)
}

fn load_mesh(file: &str, size: f32) -> io::Result<(Vec<Vec3>, mq::Mesh)> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("models").join(file);
    let mut vertices = load_obj_vertices(&path)?;
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    for &vertex in &vertices {
        min = min.min(vertex);
        max = max.max(vertex);
    }
    let extent = (max - min).max_element();
    if !extent.is_finite() || extent <= 0.0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid mesh bounds",
        ));
    }

    let center = min + (max - min) * 0.5;
    let scale = size / extent;
    let mut visual_vertices = Vec::with_capacity(vertices.len());
    for vertex in &mut vertices {
        *vertex = (*vertex - center) * scale;
        visual_vertices.push(mq::Vertex::new2(to_mq(*vertex), mq::Vec2::ZERO, mq::PURPLE));
    }

    let mut indices = Vec::new();
    for line in BufReader::new(File::open(&path)?).lines() {
        let line = line?;
        let content = match line.split_once('#') {
            Some((content, _)) => content,
            None => &line,
        };
        let mut fields = content.split_whitespace();
        if fields.next() != Some("f") {
            continue;
        }
        let mut face = Vec::new();
        for field in fields {
            let number = match field.split_once('/') {
                Some((number, _)) => number,
                None => field,
            };
            let Ok(index) = number.parse::<usize>() else {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid OBJ face",
                ));
            };
            if index == 0 || index > vertices.len() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "OBJ face index out of range",
                ));
            }
            let Ok(index) = u16::try_from(index - 1) else {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "too many OBJ vertices",
                ));
            };
            face.push(index);
        }
        if face.len() < 3 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "OBJ face has fewer than three vertices",
            ));
        }
        for i in 1..face.len() - 1 {
            indices.extend_from_slice(&[face[0], face[i], face[i + 1]]);
        }
    }
    if indices.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "OBJ contains no faces",
        ));
    }
    let visual = mq::Mesh {
        vertices: visual_vertices,
        indices,
        texture: None,
    };
    Ok((vertices, visual))
}

fn draw_mesh_body(body: &RigidBody3D, mesh: &mq::Mesh) {
    let position = to_mq(rigid_body_3d_position(body));
    let rotation = to_mq_quat(rigid_body_3d_rotation(body));
    let transform = mq::Mat4::from_rotation_translation(rotation, position);

    let gl = unsafe { mq::get_internal_gl() };
    gl.quad_gl.push_model_matrix(transform);
    mq::draw_mesh(mesh);
    gl.quad_gl.pop_model_matrix();
}

#[macroquad::main("Newton meshes")]
async fn main() {
    let target = vec3(0.0, 4.0, 0.0);
    let mut yaw = -0.9_f32;
    let mut pitch = 0.8_f32;
    let mut distance = 32.0_f32;
    let mut last_mouse = mouse_position();

    let mut world = init_world();
    start_world(&mut world);
    set_world_gravity(&mut world, Vec3::new(0.0, -9.81, 0.0));
    set_world_time(&mut world, 0.6);

    create_plane_rigid_body_3d(&mut world, Vec3::new(0.0, 1.0, 0.0), 0.0);

    let mut bodies = Vec::new();
    let mut meshes = Vec::new();
    for (file, size, position) in [
        ("humanoid.obj", 3.0, Vec3::new(0.0, 23.0, 0.0)),
        ("building.obj", 15.0, Vec3::new(1.5, 5.0, 0.0)),
        ("building.obj", 15.0, Vec3::new(-1.5, 5.0, 0.0)),
    ] {
        let (vertices, visual) = load_mesh(file, size).unwrap_or_else(|error| panic!("could not load {file}: {error}"));
        let id = create_mesh_rigid_body_3d(&mut world, Dynamic, position, Quat::IDENTITY, vertices, 20.0);
        bodies.push((id, meshes.len()));
        meshes.push(visual);
    }

    let (plane_vertices, plane_visual) = load_mesh("plane.obj", 5.0).expect("could not load plane.obj");
    let plane_mesh_index = meshes.len();
    meshes.push(plane_visual);

    // Macroquad's default draw buffers are smaller than some of these OBJ files.
    let mut vertex_capacity = 0;
    let mut index_capacity = 0;
    for mesh in &meshes {
        vertex_capacity = vertex_capacity.max(mesh.vertices.len());
        index_capacity = index_capacity.max(mesh.indices.len());
    }
    mq::gl_set_drawcall_buffer_capacity(vertex_capacity + 1, index_capacity + 1);

    let projectile_mass = 40.0_f32;
    let projectile_speed = 25.0_f32;
    let projectile_interval = 1.0_f32;
    let projectile_origin = Vec3::new(0.0, 5.0, -20.0);
    let projectile_target = Vec3::new(0.0, 5.0, 20.0);
    let projectile_direction = (projectile_target - projectile_origin).normalize();
    let mut projectile_timer = 0.0_f32;
    let mut done = false;

    loop {
        let frame_time = get_frame_time();

        projectile_timer += frame_time;
        if projectile_timer >= projectile_interval && done == false {
            projectile_timer = 0.0;
            let id = create_mesh_rigid_body_3d(
                &mut world,
                Dynamic,
                Vec3::new(0.0, 12.0, -20.0),
                Quat::IDENTITY,
                plane_vertices.clone(),
                projectile_mass,
            );
            bodies.push((id, plane_mesh_index));
            let impulse = projectile_direction * projectile_speed * projectile_mass;
            apply_impulse_to_rigid_body_3d(&mut world, id, impulse);
            done = true;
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

        for &(id, mesh_index) in &bodies {
            if let Some(body) = get_rigid_body_3d(&world, id) {
                draw_mesh_body(body, &meshes[mesh_index]);
            }
        }

        next_frame().await;
    }
}
