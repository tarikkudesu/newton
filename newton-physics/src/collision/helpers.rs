use crate::body::{RigidBody3D, RigidBodyShape3D};
use simplemath::Vec3;

pub(crate) trait SupportMap {
    fn interior_point(&self) -> Vec3;
    fn support(&self, direction: Vec3) -> Vec3;
}

impl SupportMap for RigidBody3D {
    fn interior_point(&self) -> Vec3 {
        match &self.shape {
            RigidBodyShape3D::Mesh(mesh) => {
                self.transform.position + self.transform.rotation * mesh.local_interior
            }
            _ => self.transform.position,
        }
    }

    fn support(&self, direction: Vec3) -> Vec3 {
        let local = self.transform.rotation.inverse() * direction;
        let vertex = match &self.shape {
            RigidBodyShape3D::Mesh(mesh) => {
                let best = mesh
                    .vertices
                    .iter()
                    .map(|v| v.dot(local))
                    .max_by(f32::total_cmp)
                    .expect("validated mesh has vertices");
                let mut sum = Vec3::ZERO;
                let mut count = 0;
                for &vertex in mesh.vertices.iter() {
                    if vertex.dot(local) == best {
                        sum += vertex;
                        count += 1;
                    }
                }
                sum / count as f32
            }
            RigidBodyShape3D::Box(_) => {
                let h = self.half_dimensions();
                let choose = |value: f32, extent: f32| {
                    if value > 0.0 {
                        extent
                    } else if value < 0.0 {
                        -extent
                    } else {
                        0.0
                    }
                };
                Vec3::new(
                    choose(local.x, h.x),
                    choose(local.y, h.y),
                    choose(local.z, h.z),
                )
            }
            RigidBodyShape3D::Sphere(s) => {
                return self.transform.position + direction.normalize_or_zero() * s.radius
            }
            RigidBodyShape3D::Plane(_) => unreachable!("planes have no finite support point"),
        };
        self.transform.position + self.transform.rotation * vertex
    }
}

#[derive(Debug)]
pub(crate) struct MinkowskiSupportData {
    pub(crate) point: Vec3,
    pub(crate) point_a: Vec3,
    pub(crate) point_b: Vec3,
}

pub(crate) fn minkowski_support(
    a: &dyn SupportMap,
    b: &dyn SupportMap,
    direction: Vec3,
) -> MinkowskiSupportData {
    let point_a: Vec3 = a.support(-direction);
    let point_b: Vec3 = b.support(direction);
    MinkowskiSupportData {
        point: point_b - point_a,
        point_a,
        point_b,
    }
}

pub(crate) fn origin_ray_lies_outside_face(v_0: Vec3, v_1: Vec3, v_2: Vec3) -> bool {
    let d = v_1.cross(v_2).dot(v_0);
    d < 0.0
}

pub(crate) fn normal_toward_origin(
    v_0: Vec3,
    v_1: &mut MinkowskiSupportData,
    v_2: &mut MinkowskiSupportData,
) -> Vec3 {
    let normal: Vec3 = (v_1.point - v_0).cross(v_2.point - v_0);
    if normal.dot(v_0) > 0.0 {
        std::mem::swap(v_1, v_2);
        -normal
    } else {
        normal
    }
}

pub(crate) fn replace_portal_vertex(
    v_0: Vec3,
    v_1: &mut MinkowskiSupportData,
    v_2: &mut MinkowskiSupportData,
    v_3: &mut MinkowskiSupportData,
    v_4: MinkowskiSupportData,
) {
    let d_1 = v_4.point.cross(v_1.point).dot(v_0);
    let d_2 = v_4.point.cross(v_2.point).dot(v_0);
    let d_3 = v_4.point.cross(v_3.point).dot(v_0);

    if d_1 < 0.0 {
        if d_2 < 0.0 {
            *v_1 = v_4;
        } else {
            *v_3 = v_4;
        }
    } else if d_3 < 0.0 {
        *v_2 = v_4;
    } else {
        *v_1 = v_4;
    }
}

pub(crate) fn outward_portal_normal(v_0: Vec3, v_1: Vec3, v_2: Vec3, v_3: Vec3) -> Vec3 {
    let normal = (v_2 - v_1).cross(v_3 - v_1);
    if normal.dot(v_0 - v_1) > 0.0 {
        -normal
    } else {
        normal
    }
}

fn closest_weights_on_triangle(a: Vec3, b: Vec3, c: Vec3) -> (f32, f32, f32) {
    let ab = b - a;
    let ac = c - a;
    let ap = -a;

    // A nearly collapsed portal still has a useful closest edge or vertex.
    let scale = ab
        .length_squared()
        .max(ac.length_squared())
        .max((c - b).length_squared());
    if ab.cross(ac).length_squared() <= scale * scale * 1.0e-12 {
        let mut best = (1.0, 0.0, 0.0);
        let mut best_distance = a.length_squared();
        for (start, end, to_weights) in [(a, b, 0_usize), (a, c, 1), (b, c, 2)] {
            let edge = end - start;
            let t = if edge.length_squared() > 0.0 {
                ((-start).dot(edge) / edge.length_squared()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let distance = (start + edge * t).length_squared();
            if distance < best_distance {
                best_distance = distance;
                best = match to_weights {
                    0 => (1.0 - t, t, 0.0),
                    1 => (1.0 - t, 0.0, t),
                    _ => (0.0, 1.0 - t, t),
                };
            }
        }
        return best;
    }

    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);

    if d1 <= 0.0 && d2 <= 0.0 {
        return (1.0, 0.0, 0.0);
    }

    let bp = -b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);

    if d3 >= 0.0 && d4 <= d3 {
        return (0.0, 1.0, 0.0);
    }

    let vc = d1 * d4 - d3 * d2;

    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (1.0 - v, v, 0.0);
    }

    let cp = -c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);

    if d6 >= 0.0 && d5 <= d6 {
        return (0.0, 0.0, 1.0);
    }

    let vb = d5 * d2 - d1 * d6;

    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (1.0 - w, 0.0, w);
    }

    let va = d3 * d6 - d5 * d4;

    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (0.0, 1.0 - w, w);
    }

    let denom = va + vb + vc;

    let v = vb / denom;
    let w = vc / denom;

    (1.0 - v - w, v, w)
}

pub(crate) fn reconstruct_contact_points(
    v_1: &MinkowskiSupportData,
    v_2: &MinkowskiSupportData,
    v_3: &MinkowskiSupportData,
) -> (Vec3, Vec3) {
    let (w1, w2, w3) = closest_weights_on_triangle(v_1.point, v_2.point, v_3.point);
    let contact_a = v_1.point_a * w1 + v_2.point_a * w2 + v_3.point_a * w3;
    let contact_b = v_1.point_b * w1 + v_2.point_b * w2 + v_3.point_b * w3;
    (contact_a, contact_b)
}
