use glam::Vec3;
use crate::physics_math::safe_normalize;
use crate::rigid_body_3d::{RigidBody3D, RigidBodyShape3D};
use crate::world::{Collision3D, World};

pub(crate) fn collision_detection(world: &World) -> Vec<Collision3D>
{
    let mut contacts = Vec::new();
    for i in 0..world.world_objects.len() {
        for j in (i + 1)..world.world_objects.len() {
            let a = &world.world_objects[i];
            let b = &world.world_objects[j];
            if a.inverse_mass == 0.0 && b.inverse_mass == 0.0 { continue; }
            let result = match (a.shape, b.shape) {
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Box(_))       =>  box_box(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Sphere(_))    =>  sphere_sphere(a, b),
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Plane(_))     =>  box_plane(a, b),
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Sphere(_))    =>  box_sphere(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Plane(_))     =>  sphere_plane(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Box(_))       =>  box_sphere(b, a).map(flip),
                (RigidBodyShape3D::Plane(_),    RigidBodyShape3D::Sphere(_))    =>  sphere_plane(b, a).map(flip),
                (RigidBodyShape3D::Plane(_),    RigidBodyShape3D::Box(_))       =>  box_plane(b, a).map(flip),
                _ => None,
            };
            if let Some((point, normal, depth)) = result
            {
                contacts.push(Collision3D { first_rigid_body_index: i, second_rigid_body_index: j,
                    collision_point: point, collision_normal: normal, penetration_depth: depth });
            }
        }
    }
    contacts
}

type Contact = (Vec3, Vec3, f32);

fn flip((point, normal, depth): Contact) -> Contact { (point, -normal, depth) }

fn sphere_sphere(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact>
{
    let (RigidBodyShape3D::Sphere(sa), RigidBodyShape3D::Sphere(sb)) = (a.shape, b.shape) else { return None; };
    let difference = b.transform.position - a.transform.position;
    let distance = difference.length();
    let depth = sa.radius + sb.radius - distance;
    if depth <= 0.0 { return None; }
    let normal = safe_normalize(difference, Vec3::X);
    let point = a.transform.position + normal * (sa.radius - depth * 0.5);
    Some((point, normal, depth))
}

fn sphere_plane(sphere: &RigidBody3D, plane: &RigidBody3D) -> Option<Contact>
{
    let (RigidBodyShape3D::Sphere(s), RigidBodyShape3D::Plane(p)) = (sphere.shape, plane.shape) else { return None; };
    let signed = p.normal.dot(sphere.transform.position) - p.distance;
    let depth = s.radius - signed;
    if depth <= 0.0 { return None; }
    Some((sphere.transform.position - p.normal * signed, -p.normal, depth))
}

fn box_corners(body: &RigidBody3D) -> [Vec3; 8]
{
    let h = body.half_dimensions();
    let mut result = [Vec3::ZERO; 8];
    for (i, corner) in result.iter_mut().enumerate()
    {
        let local = Vec3::new(
            if i & 1 == 0 { -h.x } else { h.x },
            if i & 2 == 0 { -h.y } else { h.y },
            if i & 4 == 0 { -h.z } else { h.z }
        );
        *corner = body.transform.position + body.transform.rotation * local;
    }
    result
}

fn box_plane(body: &RigidBody3D, plane: &RigidBody3D) -> Option<Contact>
{
    let RigidBodyShape3D::Plane(p) = plane.shape else { return None; };
    let mut deepest = 0.0;
    let mut point = Vec3::ZERO;
    for corner in box_corners(body) {
        let depth = p.distance - p.normal.dot(corner);
        if depth > deepest { deepest = depth; point = corner + p.normal * depth; }
    }
    if deepest > 0.0 { Some((point, -p.normal, deepest)) } else { None }
}

fn box_sphere(body: &RigidBody3D, sphere: &RigidBody3D) -> Option<Contact>
{
    let RigidBodyShape3D::Sphere(s) = sphere.shape else { return None; };
    let local: Vec3 = body.transform.rotation.inverse() * (sphere.transform.position - body.transform.position);
    let h = body.half_dimensions();
    let closest = local.clamp(-h, h);
    let delta = local - closest;
    let squared = delta.length_squared();
    if squared >= s.radius * s.radius { return None; }
    if squared > 1.0e-12
    {
        let normal = body.transform.rotation * delta.normalize();
        return Some((body.transform.position + body.transform.rotation * closest, normal, s.radius - squared.sqrt()));
    }
    // A sphere center inside the box exits through its closest face.
    let face = h - local.abs();
    let axis = if face.x <= face.y && face.x <= face.z { Vec3::X }
        else if face.y <= face.z { Vec3::Y } else { Vec3::Z };
    let sign = if local.dot(axis) < 0.0 { -1.0 } else { 1.0 };
    let local_normal = axis * sign;
    let point = body.transform.position + body.transform.rotation * (local + local_normal * face.dot(axis));
    Some((point, body.transform.rotation * local_normal, s.radius + face.dot(axis)))
}

fn box_box(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact>
{
    let ac = box_corners(a);
    let bc = box_corners(b);
    let aa = [a.transform.rotation * Vec3::X, a.transform.rotation * Vec3::Y, a.transform.rotation * Vec3::Z];
    let ba = [b.transform.rotation * Vec3::X, b.transform.rotation * Vec3::Y, b.transform.rotation * Vec3::Z];
    let difference = b.transform.position - a.transform.position;
    let mut best_depth = f32::INFINITY;
    let mut best_axis = Vec3::X;
    // Three face axes from each box, then the nine edge cross products.
    let axes = aa.into_iter().chain(ba).chain(aa.into_iter().flat_map(|u| ba.into_iter().map(move |v| u.cross(v))));
    for candidate in axes {
        if candidate.length_squared() < 1.0e-10 { continue; }
        let axis = candidate.normalize();
        let (amin, amax) = project(&ac, axis);
        let (bmin, bmax) = project(&bc, axis);
        let overlap = amax.min(bmax) - amin.max(bmin);
        if overlap <= 0.0 { return None; }
        if overlap < best_depth {
            best_depth = overlap;
            best_axis = if difference.dot(axis) < 0.0 { -axis } else { axis };
        }
    }
    let support_a = ac.into_iter().max_by(|x, y| x.dot(best_axis).total_cmp(&y.dot(best_axis))).unwrap();
    let support_b = bc.into_iter().min_by(|x, y| x.dot(best_axis).total_cmp(&y.dot(best_axis))).unwrap();
    Some(((support_a + support_b) * 0.5, best_axis, best_depth))
}

fn project(corners: &[Vec3; 8], axis: Vec3) -> (f32, f32)
{
    let mut min = f32::INFINITY;
    let mut max = f32::NEG_INFINITY;
    for corner in corners { let value = corner.dot(axis); min = min.min(value); max = max.max(value); }
    (min, max)
}
