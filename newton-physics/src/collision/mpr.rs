use super::helpers::{
    minkowski_support,
    normal_toward_origin,
    origin_ray_lies_outside_face,
    outward_portal_normal,
    reconstruct_contact_points,
    replace_portal_vertex,
    MinkowskiSupportData,
    SupportMap,
};
use simplemath::Vec3;

const TOLERANCE: f32 = 1e-4;
const NORMAL_TOLERANCE: f32 = 1e-6;
const PORTAL_DISCOVERY_ITERATIONS: usize = 64;
const PORTAL_REFINEMENT_ITERATIONS: usize = 64;
const PENETRATION_ITERATIONS: usize = 64;

pub(crate) struct PenetrationInfo {
    pub(crate) normal:      Vec3,
    pub(crate) depth:       f32,
    pub(crate) contact_a:   Vec3,
    pub(crate) contact_b:   Vec3,
}

fn discover_portal(
    a: &dyn SupportMap,
    b: &dyn SupportMap,
) -> Option<(
    Vec3,
    MinkowskiSupportData,
    MinkowskiSupportData,
    MinkowskiSupportData,
)> {
    let mut v_0: Vec3 = b.interior_point() - a.interior_point();
    if v_0.length_squared() < 1e-12 {
        v_0 = Vec3::new(0.0, 0.00001, 0.0);
    }
    let mut direction: Vec3 = -v_0;

    let mut v_1: MinkowskiSupportData = minkowski_support(a, b, direction);
    if v_1.point.dot(direction) < 0.0 {
        return None;
    }

    direction = (v_1.point - v_0).cross(-v_0);
    if direction.length() < NORMAL_TOLERANCE {
        let edge = v_1.point - v_0;
        let axis = if edge.cross(Vec3::X).length_squared() > edge.cross(Vec3::Y).length_squared() {
            Vec3::X
        } else {
            Vec3::Y
        };
        direction = edge.cross(axis);
        if direction.length_squared() < NORMAL_TOLERANCE * NORMAL_TOLERANCE {
            return None;
        }
    }

    let mut v_2: MinkowskiSupportData = minkowski_support(a, b, direction);
    if v_2.point.dot(direction) < 0.0 {
        return None;
    }

    direction = normal_toward_origin(v_0, &mut v_1, &mut v_2);

    let mut iter: usize = 0;
    loop {
        iter += 1;
        let v_3: MinkowskiSupportData = minkowski_support(a, b, direction);
        if v_3.point.dot(direction) < 0.0 {
            return None;
        }

        if origin_ray_lies_outside_face(v_0, v_1.point, v_3.point) {
            v_2 = v_3;
        } else if v_3.point.cross(v_2.point).dot(v_0) < 0.0 {
            v_1 = v_3;
        } else {
            return Some((v_0, v_1, v_2, v_3));
        }

        direction = normal_toward_origin(v_0, &mut v_1, &mut v_2);
        if iter >= PORTAL_DISCOVERY_ITERATIONS {
            break;
        }
    }
    None
}

fn refine_portal(
    a: &dyn SupportMap,
    b: &dyn SupportMap,
) -> Option<(
    Vec3,
    MinkowskiSupportData,
    MinkowskiSupportData,
    MinkowskiSupportData,
)> {
    let (v_0, mut v_1, mut v_2, mut v_3) = discover_portal(a, b)?;
    let mut hit = false;
    let mut iter = 0;
    loop {
        let mut normal = (v_2.point - v_1.point).cross(v_3.point - v_1.point);
        if normal.length() < NORMAL_TOLERANCE {
            return None;
        }

        normal = normal.normalize();
        let direction = normal.dot(v_1.point);
        if direction >= 0.0 {
            hit = true;
        }

        let v_4: MinkowskiSupportData = minkowski_support(a, b, normal);
        let delta = (v_4.point - v_3.point).dot(normal);
        let seperation = -v_4.point.dot(normal);

        if seperation >= 0.0 {
            if hit {
                return Some((v_0, v_1, v_2, v_3));
            } else {
                return None;
            }
        }

        if delta < TOLERANCE {
            if hit {
                return Some((v_0, v_1, v_2, v_3));
            } else {
                return None;
            }
        }

        replace_portal_vertex(v_0, &mut v_1, &mut v_2, &mut v_3, v_4);

        iter += 1;
        if iter >= PORTAL_REFINEMENT_ITERATIONS {
            if hit {
                return Some((v_0, v_1, v_2, v_3));
            } else {
                return None;
            }
        }
    }
}

fn find_penetration(
    a: &dyn SupportMap,
    b: &dyn SupportMap,
    v_0: Vec3,
    v_1: &mut MinkowskiSupportData,
    v_2: &mut MinkowskiSupportData,
    v_3: &mut MinkowskiSupportData,
) -> Option<PenetrationInfo> {
    let mut converged = false;

    for _ in 0..PENETRATION_ITERATIONS {
        let mut normal = outward_portal_normal(v_0, v_1.point, v_2.point, v_3.point);

        if normal.length() < NORMAL_TOLERANCE {
            return None;
        }

        normal = normal.normalize();
        let v_4 = minkowski_support(a, b, normal);
        let advancement = normal.dot(v_4.point - v_1.point);
        if advancement <= TOLERANCE {
            converged = true;
            break;
        }

        replace_portal_vertex(v_0, v_1, v_2, v_3, v_4);
    }

    if !converged {
        return None;
    }

    let mut normal = outward_portal_normal(v_0, v_1.point, v_2.point, v_3.point);

    if normal.length() < NORMAL_TOLERANCE {
        return None;
    }

    normal = normal.normalize();

    let (contact_a, contact_b) = reconstruct_contact_points(v_1, v_2, v_3);
    let depth = (contact_b - contact_a).dot(normal);

    Some(PenetrationInfo {
        normal,
        depth,
        contact_a,
        contact_b,
    })
}

pub(crate) fn mpr(a: &dyn SupportMap, b: &dyn SupportMap) -> Option<PenetrationInfo> {
    let center_delta = b.interior_point() - a.interior_point();
    if center_delta.length_squared() > 1.0e-12 {
        let first = minkowski_support(a, b, -center_delta);
        if center_delta.cross(first.point).length_squared()
            <= center_delta.length_squared() * first.point.length_squared() * 1.0e-12
            && first.point.dot(center_delta) < 0.0
        {
            let depth = first.point.length();
            if depth > 0.0 {
                return Some(PenetrationInfo {
                    normal: first.point / depth,
                    depth,
                    contact_a: first.point_a,
                    contact_b: first.point_b,
                });
            }
        }
    }
    let (v_0, mut v_1, mut v_2, mut v_3) = refine_portal(a, b)?;
    let penetration = find_penetration(a, b, v_0, &mut v_1, &mut v_2, &mut v_3)?;
    Some(penetration)
}
