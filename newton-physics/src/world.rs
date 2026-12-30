use crate::body::{
    BallJoint3d, BoxRigidBody3D, MeshRigidBody3D, PlaneRigidBody3D, RigidBody3D, RigidBodyShape3D,
    RigidBodyType3D, SphereRigidBody3D, Transform3D,
};
use crate::collision::{collision_detection, collision_response};
use crate::joint::solve_ball_joint;
use rayon::prelude::*;
use simplemath::{Mat3, Quat, Vec3};
use std::sync::Arc;
use std::time::Instant;

#[derive(Clone, Copy, Debug)]
pub struct Collision3D {
    pub first_rigid_body_index: usize,
    pub second_rigid_body_index: usize,
    pub collision_point: Vec3,
    pub collision_normal: Vec3,
    pub penetration_depth: f32,
}

#[derive(Debug)]
pub struct World {
    time: f32,
    running: bool,
    gravity: Vec3,
    time_scale: f32,
    fixed_time_step: f32,
    accumulated_time: f32,
    last_frame_at: Option<Instant>,
    collisions: Vec<Collision3D>,
    joints: Vec<BallJoint3d>,
    pub(crate) world_objects: Vec<RigidBody3D>,
}

impl World {
    pub fn time(&self) -> f32 {
        self.time
    }
    pub fn gravity(&self) -> Vec3 {
        self.gravity
    }
    pub fn is_running(&self) -> bool {
        self.running
    }
    pub fn time_scale(&self) -> f32 {
        self.time_scale
    }
    pub fn body_count(&self) -> usize {
        self.world_objects.len()
    }
    pub fn collisions(&self) -> &[Collision3D] {
        &self.collisions
    }
    pub fn joints(&self) -> &[BallJoint3d] {
        &self.joints
    }
    pub fn get_rigid_body_3d_mut(&mut self, index: usize) -> Option<&mut RigidBody3D> {
        self.world_objects.get_mut(index)
    }
}

pub fn init_world() -> World {
    World {
        time: 0.0,
        running: false,
        time_scale: 1.0,
        accumulated_time: 0.0,
        gravity: Vec3::new(0.0, -9.81, 0.0),
        fixed_time_step: 1.0 / 120.0,
        world_objects: Vec::new(),
        collisions: Vec::new(),
        last_frame_at: None,
        joints: Vec::new(),
    }
}

pub fn destroy_world(world: &mut World) {
    world.joints.clear();
    world.collisions.clear();
    world.world_objects.clear();
    world.accumulated_time = 0.0;
    world.last_frame_at = None;
    world.running = false;
}

pub fn start_world(world: &mut World) {
    if !world.running {
        world.last_frame_at = None;
    }
    world.running = true;
}
pub fn stop_world(world: &mut World) {
    world.running = false;
}
pub fn set_world_gravity(world: &mut World, gravity: Vec3) {
    if gravity.is_finite() {
        world.gravity = gravity;
    }
}
pub fn set_world_time(world: &mut World, time_scale: f32) {
    if time_scale.is_finite() && time_scale >= 0.0 {
        world.time_scale = time_scale;
    }
}

pub fn world_loop(world: &mut World, frame_time: f32) {
    if !world.running || !frame_time.is_finite() || frame_time <= 0.0 {
        return;
    }
    let scaled = frame_time * world.time_scale;
    if !scaled.is_finite() {
        return;
    }
    world.accumulated_time += scaled;
    while world.accumulated_time >= world.fixed_time_step {
        world_fixed_update(world, world.fixed_time_step);
        world.time += world.fixed_time_step;
        world.accumulated_time -= world.fixed_time_step;
    }
}

pub fn get_frame_time(world: &mut World) -> f32 {
    let now = Instant::now();
    let frame_time = if let Some(previous) = world.last_frame_at {
        (now - previous).as_secs_f32()
    } else {
        0.0
    };
    world.last_frame_at = Some(now);
    frame_time
}

fn new_body(
    kind: RigidBodyType3D,
    shape: RigidBodyShape3D,
    position: Vec3,
    rotation: Quat,
    mass: f32,
    inverse_inertia: Mat3,
) -> RigidBody3D {
    let dynamic = kind == RigidBodyType3D::Dynamic;
    RigidBody3D {
        rigid_body_type: kind,
        shape,
        transform: Transform3D { position, rotation },
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        accumulated_force: Vec3::ZERO,
        accumulated_torque: Vec3::ZERO,
        inverse_mass: if dynamic { 1.0 / mass } else { 0.0 },
        inverse_inertia: if dynamic { inverse_inertia } else { Mat3::ZERO },
        friction: 0.5,
        bounciness: 0.0,
    }
}

pub fn create_box_rigid_body_3d(
    world: &mut World,
    kind: RigidBodyType3D,
    position: Vec3,
    rotation: Quat,
    dimensions: Vec3,
    mass: f32,
) -> usize {
    assert!(position.is_finite() && rotation.is_finite() && rotation.length_squared() > 0.0);
    assert!(dimensions.is_finite() && dimensions.min_element() > 0.0);
    assert!(mass.is_finite() && mass > 0.0);
    let inertia = dimensions * dimensions;
    let inverse_inertia = Mat3::from_diagonal(Vec3::new(
        12.0 / (mass * (inertia.y + inertia.z)),
        12.0 / (mass * (inertia.x + inertia.z)),
        12.0 / (mass * (inertia.x + inertia.y)),
    ));
    let shape = RigidBodyShape3D::Box(BoxRigidBody3D {
        half_width: dimensions.x * 0.5,
        half_height: dimensions.y * 0.5,
        half_depth: dimensions.z * 0.5,
    });
    let index = world.world_objects.len();
    world.world_objects.push(new_body(
        kind,
        shape,
        position,
        rotation.normalize(),
        mass,
        inverse_inertia,
    ));
    index
}

pub fn create_plane_rigid_body_3d(world: &mut World, normal: Vec3, distance: f32) -> usize {
    assert!(normal.is_finite() && normal.length_squared() > 0.0 && distance.is_finite());
    let length = normal.length();
    let shape = RigidBodyShape3D::Plane(PlaneRigidBody3D {
        normal: normal / length,
        distance: distance / length,
    });
    let index = world.world_objects.len();
    world.world_objects.push(new_body(
        RigidBodyType3D::Static,
        shape,
        Vec3::ZERO,
        Quat::IDENTITY,
        1.0,
        Mat3::ZERO,
    ));
    index
}

pub fn create_sphere_rigid_body_3d(
    world: &mut World,
    kind: RigidBodyType3D,
    position: Vec3,
    radius: f32,
    mass: f32,
) -> usize {
    assert!(position.is_finite() && radius.is_finite() && radius > 0.0);
    assert!(mass.is_finite() && mass > 0.0);
    let inverse = 5.0 / (2.0 * mass * radius * radius);
    let index = world.world_objects.len();
    world.world_objects.push(new_body(
        kind,
        RigidBodyShape3D::Sphere(SphereRigidBody3D { radius }),
        position,
        Quat::IDENTITY,
        mass,
        Mat3::from_diagonal(Vec3::splat(inverse)),
    ));
    index
}

pub fn create_mesh_rigid_body_3d(
    world: &mut World,
    kind: RigidBodyType3D,
    position: Vec3,
    rotation: Quat,
    vertices: Arc<Vec<Vec3>>,
    mass: f32,
) -> usize {
    assert!(position.is_finite() && rotation.is_finite() && rotation.length_squared() > 0.0);
    assert!(mass.is_finite() && mass > 0.0);
    assert!(
        vertices.len() >= 4 && vertices.iter().all(|v| v.is_finite()),
        "mesh needs finite, non-coplanar vertices"
    );
    let min = vertices
        .par_iter()
        .copied()
        .reduce(|| Vec3::splat(f32::INFINITY), |a, b| a.min(b));
    let max = vertices
        .par_iter()
        .copied()
        .reduce(|| Vec3::splat(f32::NEG_INFINITY), |a, b| a.max(b));
    let interior = vertices.par_iter().copied().sum::<Vec3>() / vertices.len() as f32;
    let scale = (max - min).max_element();
    assert!(scale.is_finite() && scale > 0.0 && interior.is_finite());
    let p0 = vertices[0];
    let epsilon = scale * 1.0e-6;
    let edge = vertices
        .iter()
        .map(|&v| v - p0)
        .find(|v| v.length() > epsilon)
        .expect("mesh vertices must span a volume");
    let face = vertices
        .iter()
        .map(|&v| v - p0)
        .find(|v| edge.cross(*v).length() > epsilon * scale)
        .expect("mesh vertices must span a volume");
    assert!(
        vertices
            .iter()
            .any(|&v| (v - p0).dot(edge.cross(face)).abs() > epsilon * scale * scale),
        "mesh vertices must span a volume"
    );
    let dimensions = max - min;
    let squared = dimensions * dimensions;
    let inverse_inertia = Mat3::from_diagonal(Vec3::new(
        12.0 / (mass * (squared.y + squared.z)),
        12.0 / (mass * (squared.x + squared.z)),
        12.0 / (mass * (squared.x + squared.y)),
    ));
    let mesh = MeshRigidBody3D {
        local_center_of_mass: (min + max) * 0.5,
        vertices: vertices,
        local_interior: interior,
        local_min: min,
        local_max: max,
    };
    let index = world.world_objects.len();
    world.world_objects.push(new_body(
        kind,
        RigidBodyShape3D::Mesh(mesh),
        position,
        rotation.normalize(),
        mass,
        inverse_inertia,
    ));
    index
}

pub fn destroy_rigid_body_3d(world: &mut World, index: usize) -> bool {
    if index >= world.world_objects.len() {
        return false;
    }

    let mut joint_index = 0;
    while joint_index < world.joints.len() {
        let joint = &mut world.joints[joint_index];
        if joint.first_rigid_body_index == index || joint.second_rigid_body_index == index {
            world.joints.remove(joint_index);
            continue;
        }
        if joint.first_rigid_body_index > index {
            joint.first_rigid_body_index -= 1;
        }
        if joint.second_rigid_body_index > index {
            joint.second_rigid_body_index -= 1;
        }
        joint_index += 1;
    }

    world.world_objects.remove(index);
    world.collisions.clear();
    true
}

pub fn get_rigid_body_3d(world: &World, index: usize) -> Option<&RigidBody3D> {
    world.world_objects.get(index)
}

pub fn apply_force_to_rigid_body_3d(world: &mut World, index: usize, force: Vec3) {
    if !force.is_finite() {
        return;
    }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 {
            body.accumulated_force += force;
        }
    }
}

pub fn apply_force_at_point_to_rigid_body_3d(
    world: &mut World,
    index: usize,
    force: Vec3,
    world_point: Vec3,
) {
    if !force.is_finite() || !world_point.is_finite() {
        return;
    }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 {
            body.accumulated_force += force;
            body.accumulated_torque += (world_point - body.world_center_of_mass()).cross(force);
        }
    }
}

pub fn apply_torque_to_rigid_body_3d(world: &mut World, index: usize, torque: Vec3) {
    if !torque.is_finite() {
        return;
    }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 {
            body.accumulated_torque += torque;
        }
    }
}

pub fn apply_impulse_to_rigid_body_3d(world: &mut World, index: usize, impulse: Vec3) {
    if !impulse.is_finite() {
        return;
    }
    if let Some(body) = world.world_objects.get_mut(index) {
        body.velocity += impulse * body.inverse_mass;
    }
}

pub fn create_joint_3d(
    world: &mut World,
    body_a_index: usize,
    body_b_index: usize,
    world_anchor: Vec3,
) -> usize {
    assert!(body_a_index < world.world_objects.len() && body_b_index < world.world_objects.len());
    assert!(body_a_index != body_b_index);
    assert!(world_anchor.is_finite());
    let a = get_rigid_body_3d(world, body_a_index).unwrap();
    let b = get_rigid_body_3d(world, body_b_index).unwrap();
    assert!(
        a.rigid_body_type == RigidBodyType3D::Dynamic
            || b.rigid_body_type == RigidBodyType3D::Dynamic
    );
    assert!(matches!(
        a.shape,
        RigidBodyShape3D::Sphere(_) | RigidBodyShape3D::Box(_)
    ));
    assert!(matches!(
        b.shape,
        RigidBodyShape3D::Sphere(_) | RigidBodyShape3D::Box(_)
    ));

    let local_a = a.transform.rotation.inverse() * (world_anchor - a.transform.position);
    let local_b = b.transform.rotation.inverse() * (world_anchor - b.transform.position);
    let result = world.joints.len();
    world.joints.push(BallJoint3d {
        first_rigid_body_index: body_a_index,
        second_rigid_body_index: body_b_index,
        local_anchor_a: local_a,
        local_anchor_b: local_b,
    });
    result
}

pub fn destroy_joint_3d(world: &mut World, index: usize) -> bool {
    if index >= world.joints.len() {
        return false;
    }
    world.joints.remove(index);
    true
}

fn integrate_forces(world: &mut World, dt: f32) {
    world.world_objects.par_iter_mut().for_each(|body| {
        if body.inverse_mass == 0.0 {
            return;
        }
        body.velocity += (world.gravity + body.accumulated_force * body.inverse_mass) * dt;
        body.angular_velocity += body.world_inverse_inertia() * body.accumulated_torque * dt;
        body.angular_velocity = body.angular_velocity * (-0.5 * dt).exp();
    });
}

fn integrate_transforms(world: &mut World, dt: f32) {
    world.world_objects.par_iter_mut().for_each(|body| {
        if body.inverse_mass == 0.0 {
            return;
        }
        let center_of_mass = body.world_center_of_mass() + body.velocity * dt;
        body.transform.rotation = (Quat::from_scaled_axis(body.angular_velocity * dt)
            * body.transform.rotation)
            .normalize();
        body.transform.position =
            center_of_mass - body.transform.rotation * body.local_center_of_mass();
    });
}

fn clear_forces(world: &mut World) {
    world.world_objects.par_iter_mut().for_each(|body| {
        body.accumulated_force = Vec3::ZERO;
        body.accumulated_torque = Vec3::ZERO;
    });
}

fn world_fixed_update(world: &mut World, dt: f32) {
    integrate_forces(world, dt);
    integrate_transforms(world, dt);

    for pass in 0..8 {
        for joint_index in 0..world.joints.len() {
            let joint = world.joints[joint_index];
            solve_ball_joint(world, &joint);
        }
        if pass != 0 && pass != 3 && pass != 7 {
            continue;
        }
        let collisions = collision_detection(world);
        if collisions.is_empty() && world.joints.is_empty() {
            break;
        }
        collision_response(world, &collisions);
        if pass == 7 {
            for c in &collisions {
                let alignment = c.collision_normal.dot(world.gravity);
                if alignment == 0.0 {
                    continue;
                }
                let index = if alignment > 0.0 {
                    c.first_rigid_body_index
                } else {
                    c.second_rigid_body_index
                };
                let body = &mut world.world_objects[index];
                if body.inverse_mass > 0.0
                    && body.velocity.length_squared() < 1.0e-6
                    && body.angular_velocity.length_squared() < 1.0e-6
                {
                    body.velocity = Vec3::ZERO;
                    body.angular_velocity = Vec3::ZERO;
                }
            }
        }
    }
    clear_forces(world);
}
