use glam::{Mat3, Quat, Vec3};
use crate::collision_detection::collision_detection;
use crate::collision_response::collision_response;
use crate::physics_math::valid_vector;
use crate::rigid_body_3d::{BoxRigidBody3D, PlaneRigidBody3D, RigidBody3D, RigidBodyShape3D, RigidBodyType3D, SphereRigidBody3D, Transform3D};

#[derive(Clone, Copy, Debug)]
pub struct Collision3D
{
    pub first_rigid_body_index: usize,
    pub second_rigid_body_index: usize,
    pub collision_point: Vec3,
    pub collision_normal: Vec3,
    pub penetration_depth: f32,
}

#[derive(Debug)]
pub struct World
{
    time: f32,
    running: bool,
    gravity: Vec3,
    time_scale: f32,
    fixed_time_step: f32,
    accumulated_time: f32,
    collisions: Vec<Collision3D>,
    pub(crate) world_objects: Vec<RigidBody3D>,
}

impl World
{
    pub fn time(&self)                                      -> f32 { self.time }
    pub fn gravity(&self)                                   -> Vec3 { self.gravity }
    pub fn is_running(&self)                                -> bool { self.running }
    pub fn time_scale(&self)                                -> f32 { self.time_scale }
    pub fn body_count(&self)                                -> usize { self.world_objects.len() }
    pub fn collisions(&self)                                -> &[Collision3D] { &self.collisions }
    pub fn get_rigid_body_3d_mut(&mut self, index: usize)   -> Option<&mut RigidBody3D> { self.world_objects.get_mut(index) }
}

pub fn init_world() -> World
{
    World
    {   
        time: 0.0,
        running: false,
        time_scale: 1.0,
        accumulated_time: 0.0,
        gravity: Vec3::new(0.0, -9.81, 0.0),
        fixed_time_step: 1.0 / 120.0,
        world_objects: Vec::new(),
        collisions: Vec::new()
    }
}

pub fn destroy_world(world: &mut World)
{
    world.running = false;
    world.collisions.clear();
    world.world_objects.clear();
    world.accumulated_time = 0.0;
}

pub fn start_world(world: &mut World)                       { world.running = true; }
pub fn stop_world(world: &mut World)                        { world.running = false; }
pub fn set_world_gravity(world: &mut World, gravity: Vec3)  { if valid_vector(gravity) { world.gravity = gravity; } }
pub fn set_world_time(world: &mut World, time_scale: f32)   { if time_scale.is_finite() && time_scale >= 0.0 { world.time_scale = time_scale; } }

pub fn world_loop(world: &mut World, frame_time: f32)
{
    if !world.running || !frame_time.is_finite() || frame_time <= 0.0 { return; }
    let scaled = frame_time * world.time_scale;
    if !scaled.is_finite() { return; }
    world.accumulated_time += scaled;
    while world.accumulated_time >= world.fixed_time_step {
        world_fixed_update(world, world.fixed_time_step);
        world.time += world.fixed_time_step;
        world.accumulated_time -= world.fixed_time_step;
    }
}

fn new_body(kind: RigidBodyType3D, shape: RigidBodyShape3D, position: Vec3, rotation: Quat, mass: f32, inverse_inertia: Mat3) -> RigidBody3D
{
    let dynamic = kind == RigidBodyType3D::Dynamic;
    RigidBody3D
    {
        rigid_body_type: kind,
        shape,
        transform: Transform3D { position, rotation },
        velocity: Vec3::ZERO, angular_velocity: Vec3::ZERO,
        accumulated_force: Vec3::ZERO, accumulated_torque: Vec3::ZERO,
        inverse_mass: if dynamic { 1.0 / mass } else { 0.0 },
        inverse_inertia: if dynamic { inverse_inertia } else { Mat3::ZERO },
        friction: 0.5, bounciness: 0.0
    }
}

pub fn create_box_rigid_body_3d(world: &mut World, kind: RigidBodyType3D, position: Vec3, rotation: Quat, dimensions: Vec3, mass: f32) -> usize
{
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
        half_width: dimensions.x * 0.5, half_height: dimensions.y * 0.5,
        half_depth: dimensions.z * 0.5 });
    let index = world.world_objects.len();
    world.world_objects.push(new_body(kind, shape, position, rotation.normalize(), mass, inverse_inertia));
    index
}

pub fn create_plane_rigid_body_3d(world: &mut World, normal: Vec3, distance: f32) -> usize
{
    assert!(normal.is_finite() && normal.length_squared() > 0.0 && distance.is_finite());
    let length = normal.length();
    let shape = RigidBodyShape3D::Plane(PlaneRigidBody3D { normal: normal / length, distance: distance / length });
    let index = world.world_objects.len();
    world.world_objects.push(new_body(RigidBodyType3D::Static, shape, Vec3::ZERO, Quat::IDENTITY, 1.0, Mat3::ZERO));
    index
}

pub fn create_sphere_rigid_body_3d(world: &mut World, kind: RigidBodyType3D, position: Vec3, radius: f32, mass: f32) -> usize
{
    assert!(position.is_finite() && radius.is_finite() && radius > 0.0);
    assert!(mass.is_finite() && mass > 0.0);
    let inverse = 5.0 / (2.0 * mass * radius * radius);
    let index = world.world_objects.len();
    world.world_objects.push(new_body(kind, RigidBodyShape3D::Sphere(SphereRigidBody3D { radius }),
        position, Quat::IDENTITY, mass, Mat3::from_diagonal(Vec3::splat(inverse))));
    index
}

pub fn destroy_rigid_body_3d(world: &mut World, index: usize) -> bool
{
    if index >= world.world_objects.len() { return false; }
    world.world_objects.remove(index);
    world.collisions.clear();
    true
}

pub fn get_rigid_body_3d(world: &World, index: usize) -> Option<&RigidBody3D>
{
    world.world_objects.get(index)
}

pub fn apply_force_to_rigid_body_3d(world: &mut World, index: usize, force: Vec3)
{
    if !force.is_finite() { return; }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 { body.accumulated_force += force; }
    }
}

pub fn apply_force_at_point_to_rigid_body_3d(world: &mut World, index: usize, force: Vec3, world_point: Vec3)
{
    if !force.is_finite() || !world_point.is_finite() { return; }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 {
            body.accumulated_force += force;
            body.accumulated_torque += (world_point - body.transform.position).cross(force);
        }
    }
}

pub fn apply_torque_to_rigid_body_3d(world: &mut World, index: usize, torque: Vec3)
{
    if !torque.is_finite() { return; }
    if let Some(body) = world.world_objects.get_mut(index) {
        if body.inverse_mass > 0.0 { body.accumulated_torque += torque; }
    }
}

pub fn apply_impulse_to_rigid_body_3d(world: &mut World, index: usize, impulse: Vec3)
{
    if !impulse.is_finite() { return; }
    if let Some(body) = world.world_objects.get_mut(index) {
        body.velocity += impulse * body.inverse_mass;
    }
}

fn world_fixed_update(world: &mut World, dt: f32)
{
    for body in &mut world.world_objects
    {
        if body.inverse_mass == 0.0 { continue; }
        body.velocity += (world.gravity + body.accumulated_force * body.inverse_mass) * dt;
        body.angular_velocity += body.world_inverse_inertia() * body.accumulated_torque * dt;
        body.transform.position += body.velocity * dt;
        let change = Quat::from_scaled_axis(body.angular_velocity * dt);
        body.transform.rotation = (change * body.transform.rotation).normalize();
    }
    // Detect after movement so the contacts and penetration depths refer to current poses.
    world.collisions = collision_detection(world);
    for collision in world.collisions.clone() { collision_response(world, &collision); }
    for body in &mut world.world_objects
    {
        body.accumulated_force = Vec3::ZERO;
        body.accumulated_torque = Vec3::ZERO;
    }
}
