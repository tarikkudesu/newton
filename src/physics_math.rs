use glam::{Mat3, Quat, Vec3};

pub(crate) fn valid_vector(value: Vec3) -> bool {
    value.is_finite()
}

pub(crate) fn world_inverse_inertia(local: Mat3, rotation: Quat) -> Mat3 {
    let basis = Mat3::from_quat(rotation);
    basis * local * basis.transpose()
}

pub(crate) fn safe_normalize(value: Vec3, fallback: Vec3) -> Vec3 {
    if value.length_squared() > 1.0e-12 {
        value.normalize()
    } else {
        fallback
    }
}
