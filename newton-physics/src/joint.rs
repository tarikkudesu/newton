use crate::body::{BallJoint3d, RigidBody3D};
use crate::world::World;
use simplemath::{Quat, Vec3};

fn world_anchors(joint: &BallJoint3d, a: &RigidBody3D, b: &RigidBody3D) -> (Vec3, Vec3) {
    let p_a = a.transform.position + a.transform.rotation * joint.local_anchor_a;
    let p_b = b.transform.position + b.transform.rotation * joint.local_anchor_b;
    (p_a, p_b)
}

fn effective_inverse_mass(
    a: &RigidBody3D,
    b: &RigidBody3D,
    r_a: Vec3,
    r_b: Vec3,
    axis: Vec3,
) -> f32 {
    let angular_a = (a.world_inverse_inertia() * r_a.cross(axis)).cross(r_a);
    let angular_b = (b.world_inverse_inertia() * r_b.cross(axis)).cross(r_b);
    a.inverse_mass + b.inverse_mass + axis.dot(angular_a + angular_b)
}

fn apply_velocity_impulse(
    a: &mut RigidBody3D,
    b: &mut RigidBody3D,
    r_a: Vec3,
    r_b: Vec3,
    impulse: Vec3,
) {
    a.velocity -= a.inverse_mass * impulse;
    a.angular_velocity -= a.world_inverse_inertia() * r_a.cross(impulse);
    b.velocity += b.inverse_mass * impulse;
    b.angular_velocity += b.world_inverse_inertia() * r_b.cross(impulse);
}

fn apply_position_impulse(body: &mut RigidBody3D, r: Vec3, impulse: Vec3, sign: f32) {
    if body.inverse_mass == 0.0 {
        return;
    }

    let center = body.world_center_of_mass();
    let angular_change = sign * body.world_inverse_inertia() * r.cross(impulse);
    let corrected_center = center + sign * body.inverse_mass * impulse;
    let corrected_rotation =
        (Quat::from_scaled_axis(angular_change) * body.transform.rotation).normalize();

    body.transform.rotation = corrected_rotation;
    body.transform.position = corrected_center - corrected_rotation * body.local_center_of_mass();
}

pub(crate) fn solve_ball_joint(world: &mut World, joint: &BallJoint3d) {
    let i = joint.first_rigid_body_index;
    let j = joint.second_rigid_body_index;
    if i == j || i >= world.world_objects.len() || j >= world.world_objects.len() {
        return;
    }

    let (a, b) = if i < j {
        let (left, right) = world.world_objects.split_at_mut(j);
        (&mut left[i], &mut right[0])
    } else {
        let (left, right) = world.world_objects.split_at_mut(i);
        (&mut right[0], &mut left[j])
    };

    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let (p_a, p_b) = world_anchors(joint, a, b);
        let r_a = p_a - a.world_center_of_mass();
        let r_b = p_b - b.world_center_of_mass();
        let k = effective_inverse_mass(a, b, r_a, r_b, axis);
        if !k.is_finite() || k <= 1.0e-10 {
            continue;
        }

        let error = (p_b - p_a).dot(axis);
        let position_impulse = axis * (-0.2 * error / k);
        apply_position_impulse(a, r_a, position_impulse, -1.0);
        apply_position_impulse(b, r_b, position_impulse, 1.0);

        let (p_a, p_b) = world_anchors(joint, a, b);
        let r_a = p_a - a.world_center_of_mass();
        let r_b = p_b - b.world_center_of_mass();
        let k = effective_inverse_mass(a, b, r_a, r_b, axis);
        if !k.is_finite() || k <= 1.0e-10 {
            continue;
        }

        let v_a = a.velocity + a.angular_velocity.cross(r_a);
        let v_b = b.velocity + b.angular_velocity.cross(r_b);
        let relative_speed = (v_b - v_a).dot(axis);
        let velocity_impulse = axis * (-relative_speed / k);
        apply_velocity_impulse(a, b, r_a, r_b, velocity_impulse);
    }
}
