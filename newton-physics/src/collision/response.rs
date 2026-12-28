use rayon::prelude::*;
use crate::body::{RigidBody3D};
use crate::world::{Collision3D, World};
use simplemath::Vec3;

fn group_collisions(bodies: &[RigidBody3D], collisions: &[Collision3D]) -> Vec<Vec<Collision3D>> {
    let mut next_group = vec![0; bodies.len()];
    let mut groups: Vec<Vec<Collision3D>> = Vec::new();

    for c in collisions {
        let i = c.first_rigid_body_index;
        let j = c.second_rigid_body_index;
        let g = next_group[i].max(next_group[j]);
        if g == groups.len() {
            groups.push(Vec::new());
        }
        groups[g].push(*c);

        if bodies[i].inverse_mass != 0.0 { next_group[i] = g + 1; }
        if bodies[j].inverse_mass != 0.0 { next_group[j] = g + 1; }
    }
    groups
}

pub(crate) fn collision_response(world: &mut World, collisions: &Vec<Collision3D>) {
    let groups = group_collisions(&world.world_objects, collisions);
    for group in groups {
        let results: Vec<(usize, RigidBody3D, usize, RigidBody3D)> = group
            .par_iter()
            .map(|collision| {
                let i = collision.first_rigid_body_index;
                let j = collision.second_rigid_body_index;
                let mut a = world.world_objects[i].clone();
                let mut b = world.world_objects[j].clone();
                apply_collision_impulse(&mut a, &mut b, collision);
                correct_penetration(&mut a, &mut b, collision);
                (i, a, j, b)
            }).collect();

        for (i, a, j, b) in results {
            world.world_objects[i] = a;
            world.world_objects[j] = b;
        }
    }
}

fn velocity_at(body: &RigidBody3D, offset: Vec3) -> Vec3 {
    body.velocity + body.angular_velocity.cross(offset)
}

fn impulse_denominator(
    a: &RigidBody3D,
    b: &RigidBody3D,
    ra: Vec3,
    rb: Vec3,
    direction: Vec3,
) -> f32 {
    let angular_a = (a.world_inverse_inertia() * ra.cross(direction)).cross(ra);
    let angular_b = (b.world_inverse_inertia() * rb.cross(direction)).cross(rb);
    a.inverse_mass + b.inverse_mass + direction.dot(angular_a + angular_b)
}

fn apply_impulse(a: &mut RigidBody3D, b: &mut RigidBody3D, ra: Vec3, rb: Vec3, impulse: Vec3) {
    a.velocity -= impulse * a.inverse_mass;
    b.velocity += impulse * b.inverse_mass;
    a.angular_velocity -= a.world_inverse_inertia() * ra.cross(impulse);
    b.angular_velocity += b.world_inverse_inertia() * rb.cross(impulse);
}

fn apply_collision_impulse(a: &mut RigidBody3D, b: &mut RigidBody3D, collision: &Collision3D) {
    let normal = collision.collision_normal;
    let ra = collision.collision_point - a.world_center_of_mass();
    let rb = collision.collision_point - b.world_center_of_mass();

    let relative = velocity_at(b, rb) - velocity_at(a, ra);
    let normal_speed = relative.dot(normal);
    if normal_speed >= 0.0 { return; }
    let denominator = impulse_denominator(a, b, ra, rb, normal);
    if denominator <= 1.0e-10 { return; }
    let restitution = if normal_speed < -0.5 { a.bounciness.max(b.bounciness) }
    else { 0.0 };
    let normal_impulse = -(1.0 + restitution) * normal_speed / denominator;
    apply_impulse(a, b, ra, rb, normal * normal_impulse);

    let relative = velocity_at(b, rb) - velocity_at(a, ra);
    let tangent_velocity = relative - normal * relative.dot(normal);
    if tangent_velocity.length_squared() <= 1.0e-12 { return; }
    let tangent = tangent_velocity.normalize();
    let tangent_denominator = impulse_denominator(a, b, ra, rb, tangent);
    if tangent_denominator <= 1.0e-10 { return; }
    let desired = -relative.dot(tangent) / tangent_denominator;
    let friction = (a.friction * b.friction).sqrt();
    let friction_impulse = desired.clamp(-friction * normal_impulse, friction * normal_impulse);
    apply_impulse(a, b, ra, rb, tangent * friction_impulse);
}

const CORRECTION_PERCENT: f32 = 0.8;
const SLOP: f32 = 0.001;

fn correct_penetration(a: &mut RigidBody3D, b: &mut RigidBody3D, collision: &Collision3D) {
    let inverse_total = a.inverse_mass + b.inverse_mass;
    if inverse_total == 0.0 { return; }
    let depth = (collision.penetration_depth - SLOP).max(0.0);
    let correction = collision.collision_normal * (depth * CORRECTION_PERCENT / inverse_total);
    a.transform.position -= correction * a.inverse_mass;
    b.transform.position += correction * b.inverse_mass;
}
