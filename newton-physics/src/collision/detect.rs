use rayon::prelude::*;
use super::mpr::mpr;
use crate::body::{RigidBody3D, RigidBodyShape3D};
use crate::math::safe_normalize;
use crate::world::{Collision3D, World};
use rayon::iter::IntoParallelIterator;
use simplemath::Vec3;

type Contact = (Vec3, Vec3, f32);

fn flip((point, normal, depth): Contact) -> Contact {
    (point, -normal, depth)
}

pub(crate) fn collision_detection(world: &World) -> Vec<Collision3D> {
    let count = world.world_objects.len();
    let contacts: Vec<Vec<Collision3D>> = (0..count).into_par_iter().map(|i| {
        let mut found: Vec<Collision3D> = Vec::new();
        for j in (i + 1)..count {
            let a = &world.world_objects[i];
            let b = &world.world_objects[j];
            if a.inverse_mass == 0.0 && b.inverse_mass == 0.0 { continue; }
            let result = match (&a.shape, &b.shape) {
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Box(_))           => box_box(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Sphere(_))        => sphere_sphere(a, b),
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Plane(_))         => box_plane(a, b),
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Sphere(_))        => box_sphere(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Plane(_))         => sphere_plane(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Box(_))           => box_sphere(b, a).map(flip),
                (RigidBodyShape3D::Plane(_),    RigidBodyShape3D::Sphere(_))        => sphere_plane(b, a).map(flip),
                (RigidBodyShape3D::Plane(_),    RigidBodyShape3D::Box(_))           => box_plane(b, a).map(flip),
                (RigidBodyShape3D::Mesh(_),     RigidBodyShape3D::Plane(_))         => mesh_plane(a, b),
                (RigidBodyShape3D::Plane(_),    RigidBodyShape3D::Mesh(_))          => mesh_plane(b, a).map(flip),
                (RigidBodyShape3D::Mesh(_),     RigidBodyShape3D::Box(_))           => mesh_convex(a, b),
                (RigidBodyShape3D::Box(_),      RigidBodyShape3D::Mesh(_))          => mesh_convex(a, b),
                (RigidBodyShape3D::Mesh(_),     RigidBodyShape3D::Sphere(_))        => mesh_convex(a, b),
                (RigidBodyShape3D::Sphere(_),   RigidBodyShape3D::Mesh(_))          => mesh_convex(a, b),
                (RigidBodyShape3D::Mesh(_),     RigidBodyShape3D::Mesh(_))          => mesh_convex(a, b),
                _ => None,
            };
            if let Some((point, normal, depth)) = result {
                found.push(Collision3D {
                    first_rigid_body_index: i,
                    second_rigid_body_index: j,
                    collision_point: point,
                    collision_normal: normal,
                    penetration_depth: depth,
                });
            }
        }
        found
    }).collect();
    contacts.concat()
}

fn sphere_sphere(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact> {
    let (RigidBodyShape3D::Sphere(sa), RigidBodyShape3D::Sphere(sb)) = (&a.shape, &b.shape) else {
        return None;
    };
    let difference = b.transform.position - a.transform.position;
    let distance = difference.length();
    let depth = sa.radius + sb.radius - distance;
    if depth <= 0.0 {
        return None;
    }
    let normal = safe_normalize(difference, Vec3::X);
    let point = a.transform.position + normal * (sa.radius - depth * 0.5);
    Some((point, normal, depth))
}

fn sphere_plane(sphere: &RigidBody3D, plane: &RigidBody3D) -> Option<Contact> {
    let (RigidBodyShape3D::Sphere(s), RigidBodyShape3D::Plane(p)) = (&sphere.shape, &plane.shape)
    else { return None; };
    let signed = p.normal.dot(sphere.transform.position) - p.distance;
    let depth = s.radius - signed;
    if depth <= 0.0 {
        None
    } else {
        Some((
            sphere.transform.position - p.normal * signed,
            -p.normal,
            depth,
        ))
    }
}

fn box_corners(body: &RigidBody3D) -> [Vec3; 8] {
    let h = body.half_dimensions();
    let mut corners = [
        Vec3::new(-h.x, -h.y, -h.z),
        Vec3::new( h.x, -h.y, -h.z),
        Vec3::new(-h.x,  h.y, -h.z),
        Vec3::new( h.x,  h.y, -h.z),
        Vec3::new(-h.x, -h.y,  h.z),
        Vec3::new( h.x, -h.y,  h.z),
        Vec3::new(-h.x,  h.y,  h.z),
        Vec3::new( h.x,  h.y,  h.z),
    ];

    for i in 0..8 {
        corners[i] = body.transform.position + body.transform.rotation * corners[i];
    }
    corners
}

fn box_plane(body: &RigidBody3D, plane: &RigidBody3D) -> Option<Contact> {
    let RigidBodyShape3D::Plane(p) = &plane.shape else { return None; };
    let mut deepest = 0.0;
    let mut point = Vec3::ZERO;
    for corner in box_corners(body) {
        let depth = p.distance - p.normal.dot(corner);
        if depth > deepest {
            deepest = depth;
            point = corner + p.normal * depth;
        }
    }
    if deepest > 0.0 {
        Some((point, -p.normal, deepest))
    } else {
        None
    }
}

fn box_sphere(body: &RigidBody3D, sphere: &RigidBody3D) -> Option<Contact> {
    let RigidBodyShape3D::Sphere(s) = &sphere.shape else { return None; };
    let local: Vec3 = body.transform.rotation.inverse() * (sphere.transform.position - body.transform.position);
    let h = body.half_dimensions();
    let closest = local.clamp(-h, h);
    let delta = local - closest;
    let squared = delta.length_squared();
    if squared >= s.radius * s.radius { return None; }
    if squared > 1.0e-12 {
        let normal = body.transform.rotation * delta.normalize();
        return Some((
            body.transform.position + body.transform.rotation * closest,
            normal,
            s.radius - squared.sqrt(),
        ));
    }
    // A sphere center inside the box exits through its closest face.
    let face = h - local.abs();
    let axis = if face.x <= face.y && face.x <= face.z {
        Vec3::X
    } else if face.y <= face.z {
        Vec3::Y
    } else {
        Vec3::Z
    };
    let sign = if local.dot(axis) < 0.0 { -1.0 } else { 1.0 };
    let local_normal = axis * sign;
    let point = body.transform.position + body.transform.rotation * (local + local_normal * face.dot(axis));
    Some((
        point,
        body.transform.rotation * local_normal,
        s.radius + face.dot(axis),
    ))
}

fn box_box(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact> {
    let ac = box_corners(a);
    let bc = box_corners(b);
    let aa = [
        a.transform.rotation * Vec3::X,
        a.transform.rotation * Vec3::Y,
        a.transform.rotation * Vec3::Z,
    ];
    let ba = [
        b.transform.rotation * Vec3::X,
        b.transform.rotation * Vec3::Y,
        b.transform.rotation * Vec3::Z,
    ];
    let difference = b.transform.position - a.transform.position;
    let mut best_depth = f32::INFINITY;
    let mut best_axis = Vec3::X;
    // Three face axes from each box, then the nine edge cross products.
    let axes = aa.into_iter().chain(ba).chain(aa.into_iter().flat_map(|u| ba.into_iter().map(move |v| u.cross(v))),);
    for candidate in axes {
        if candidate.length_squared() < 1.0e-10 {
            continue;
        }
        let axis = candidate.normalize();
        let (amin, amax) = project(&ac, axis);
        let (bmin, bmax) = project(&bc, axis);
        let overlap = amax.min(bmax) - amin.max(bmin);
        if overlap <= 0.0 {
            return None;
        }
        if overlap < best_depth {
            best_depth = overlap;
            best_axis = if difference.dot(axis) < 0.0 {
                -axis
            } else {
                axis
            };
        }
    }
    let support_a = ac.into_iter().max_by(|x, y| x.dot(best_axis).total_cmp(&y.dot(best_axis))).unwrap();
    let support_b = bc.into_iter().min_by(|x, y| x.dot(best_axis).total_cmp(&y.dot(best_axis))).unwrap();
    Some(((support_a + support_b) * 0.5, best_axis, best_depth))
}

fn project(corners: &[Vec3; 8], axis: Vec3) -> (f32, f32) {
    let mut min = f32::INFINITY;
    let mut max = f32::NEG_INFINITY;
    for corner in corners {
        let value = corner.dot(axis);
        min = min.min(value);
        max = max.max(value);
    }
    (min, max)
}

fn mesh_plane(body: &RigidBody3D, plane: &RigidBody3D) -> Option<Contact> {
    let mesh = match &body.shape {
        RigidBodyShape3D::Mesh(m) => m,
        _ => return None,
    };

    let p = match &plane.shape {
        RigidBodyShape3D::Plane(pl) => pl,
        _ => return None,
    };

    let mut deepest = 0.0;
    let mut point = Vec3::ZERO;
    for &vertex in mesh.vertices.iter() {
        let world_vertex = body.transform.position + body.transform.rotation * vertex;
        let depth = p.distance - p.normal.dot(world_vertex);
        if depth > deepest {
            deepest = depth;
            point = world_vertex + p.normal * depth;
        }
    }
    if deepest > 0.0 {
        Some((point, -p.normal, deepest))
    } else {
        None
    }
}

fn mesh_convex(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact> {
    if !aabbs_overlap(a, b) {
        None
    } else {
        mpr_contact(a, b)
    }
}

fn mpr_contact(a: &RigidBody3D, b: &RigidBody3D) -> Option<Contact> {
    let penetration = mpr(a, b)?;
    if !penetration.normal.is_finite()
        || !penetration.depth.is_finite()
        || !penetration.contact_a.is_finite()
        || !penetration.contact_b.is_finite()
        || penetration.depth <= 0.0
    {
        None
    } else {
        Some((
            (penetration.contact_a + penetration.contact_b) * 0.5,
            -penetration.normal,
            penetration.depth,
        ))
    }
}

fn aabbs_overlap(a: &RigidBody3D, b: &RigidBody3D) -> bool {
    let (amin, amax) = body_aabb(a);
    let (bmin, bmax) = body_aabb(b);
    amin.x <= bmax.x
        && bmin.x <= amax.x
        && amin.y <= bmax.y
        && bmin.y <= amax.y
        && amin.z <= bmax.z
        && bmin.z <= amax.z
}

fn body_aabb(body: &RigidBody3D) -> (Vec3, Vec3) {
    let (center, half) = match &body.shape {
        RigidBodyShape3D::Box(_) => (Vec3::ZERO, body.half_dimensions()),
        RigidBodyShape3D::Sphere(s) => {
            let extent = Vec3::splat(s.radius);
            return (
                body.transform.position - extent,
                body.transform.position + extent,
            );
        }
        RigidBodyShape3D::Mesh(m) => (
            (m.local_min + m.local_max) * 0.5,
            (m.local_max - m.local_min) * 0.5,
        ),
        RigidBodyShape3D::Plane(_) => unreachable!(),
    };
    let rotation = body.transform.rotation;
    let x = (rotation * Vec3::X).abs();
    let y = (rotation * Vec3::Y).abs();
    let z = (rotation * Vec3::Z).abs();
    let extent = x * half.x + y * half.y + z * half.z;
    let world_center = body.transform.position + rotation * center;
    (world_center - extent, world_center + extent)
}
