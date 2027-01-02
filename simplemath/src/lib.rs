use std::{
    iter::Sum,
    ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign},
};

#[derive(Copy, Clone, Debug)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3::new(0.0, 0.0, 0.0);
    pub const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
    pub const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
    pub const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    pub const fn new(x: f32, y: f32, z: f32) -> Vec3 {
        Vec3 { x, y, z }
    }
    pub fn splat(s: f32) -> Vec3 {
        Vec3::new(s, s, s)
    }
    pub fn dot(self, rhs: Vec3) -> f32 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }
    pub fn cross(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.y * rhs.z - self.z * rhs.y, self.z * rhs.x - self.x * rhs.z, self.x * rhs.y - self.y * rhs.x)
    }
    pub fn length_squared(self) -> f32 {
        self.dot(self)
    }
    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }
    pub fn normalize(self) -> Vec3 {
        self * (1.0 / self.length())
    }
    pub fn normalize_or_zero(self) -> Vec3 {
        let inverse_length = 1.0 / self.length();
        if inverse_length.is_finite() && inverse_length > 0.0 {
            self * inverse_length
        } else {
            Vec3::ZERO
        }
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    pub fn abs(self) -> Vec3 {
        Vec3::new(self.x.abs(), self.y.abs(), self.z.abs())
    }
    pub fn min(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x.min(rhs.x), self.y.min(rhs.y), self.z.min(rhs.z))
    }
    pub fn max(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x.max(rhs.x), self.y.max(rhs.y), self.z.max(rhs.z))
    }
    pub fn clamp(self, min: Vec3, max: Vec3) -> Vec3 {
        Vec3::new(self.x.clamp(min.x, max.x), self.y.clamp(min.y, max.y), self.z.clamp(min.z, max.z))
    }
    pub fn min_element(self) -> f32 {
        self.x.min(self.y).min(self.z)
    }
    pub fn max_element(self) -> f32 {
        self.x.max(self.y).max(self.z)
    }
}

impl Sum for Vec3 {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        iter.fold(Vec3::ZERO, |acc, v| acc + v)
    }
}

impl Add<Vec3> for Vec3 {
    type Output = Vec3;
    fn add(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}
impl Sub<Vec3> for Vec3 {
    type Output = Vec3;
    fn sub(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    fn neg(self) -> Vec3 {
        Vec3::new(-self.x, -self.y, -self.z)
    }
}
impl AddAssign<Vec3> for Vec3 {
    fn add_assign(&mut self, rhs: Vec3) {
        self.x += rhs.x;
        self.y += rhs.y;
        self.z += rhs.z;
    }
}
impl SubAssign<Vec3> for Vec3 {
    fn sub_assign(&mut self, rhs: Vec3) {
        self.x -= rhs.x;
        self.y -= rhs.y;
        self.z -= rhs.z;
    }
}
impl Mul<Vec3> for Vec3 {
    type Output = Vec3;
    fn mul(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x * rhs.x, self.y * rhs.y, self.z * rhs.z)
    }
}
impl Mul<f32> for Vec3 {
    type Output = Vec3;
    fn mul(self, rhs: f32) -> Vec3 {
        Vec3::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}
impl Mul<Vec3> for f32 {
    type Output = Vec3;
    fn mul(self, rhs: Vec3) -> Vec3 {
        rhs * self
    }
}
impl Div<f32> for Vec3 {
    type Output = Vec3;
    fn div(self, rhs: f32) -> Vec3 {
        self * (1.0 / rhs)
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Quat {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Quat {
    pub const IDENTITY: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

    pub fn from_scaled_axis(v: Vec3) -> Quat {
        let angle = v.length();
        if angle == 0.0 {
            return Quat::IDENTITY;
        }
        let half = angle * 0.5;
        let xyz = (v / angle) * half.sin();
        Quat {
            x: xyz.x,
            y: xyz.y,
            z: xyz.z,
            w: half.cos(),
        }
    }
    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite() && self.w.is_finite()
    }
    pub fn normalize(self) -> Quat {
        let scale = 1.0 / self.length_squared().sqrt();
        Quat {
            x: self.x * scale,
            y: self.y * scale,
            z: self.z * scale,
            w: self.w * scale,
        }
    }
    // Unit quaternion only.
    pub fn inverse(self) -> Quat {
        Quat {
            x: -self.x,
            y: -self.y,
            z: -self.z,
            w: self.w,
        }
    }
    pub fn quat_to_euler(&self) -> [f32; 3] {
        let q = self;
        let r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let r10 = 2.0 * (q.x * q.y + q.w * q.z);
        let r20 = 2.0 * (q.x * q.z - q.w * q.y);
        let cos_y = r00.hypot(r10);
        let y = (-r20).atan2(cos_y);
        let (x, z) = if cos_y > 1e-6 {
            let r21 = 2.0 * (q.y * q.z + q.w * q.x);
            let r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
            (r21.atan2(r22), r10.atan2(r00))
        } else {
            let r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
            let r12 = 2.0 * (q.y * q.z - q.w * q.x);
            ((-r12).atan2(r11), 0.0)
        };
        [x, y, z]
    }
}

impl Mul<Quat> for Quat {
    type Output = Quat;
    fn mul(self, rhs: Quat) -> Quat {
        Quat {
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
        }
    }
}
impl Mul<Vec3> for Quat {
    type Output = Vec3;
    fn mul(self, rhs: Vec3) -> Vec3 {
        let v = Quat { w: 0.0, x: rhs.x, y: rhs.y, z: rhs.z };
        let res = (self * v) * self.inverse();
        Vec3::new(res.x, res.y, res.z)
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Mat3 {
    pub col0: Vec3,
    pub col1: Vec3,
    pub col2: Vec3,
}

impl Mat3 {
    pub const ZERO: Mat3 = Mat3 {
        col0: Vec3::ZERO,
        col1: Vec3::ZERO,
        col2: Vec3::ZERO,
    };
    pub fn from_diagonal(d: Vec3) -> Mat3 {
        Mat3 {
            col0: Vec3::new(d.x, 0.0, 0.0),
            col1: Vec3::new(0.0, d.y, 0.0),
            col2: Vec3::new(0.0, 0.0, d.z),
        }
    }
    pub fn from_quat(q: Quat) -> Mat3 {
        Mat3 {
            col0: q * Vec3::X,
            col1: q * Vec3::Y,
            col2: q * Vec3::Z,
        }
    }
    pub fn transpose(&self) -> Mat3 {
        Mat3 {
            col0: Vec3::new(self.col0.x, self.col1.x, self.col2.x),
            col1: Vec3::new(self.col0.y, self.col1.y, self.col2.y),
            col2: Vec3::new(self.col0.z, self.col1.z, self.col2.z),
        }
    }
}
impl Mul<Vec3> for Mat3 {
    type Output = Vec3;
    fn mul(self, rhs: Vec3) -> Vec3 {
        self.col0 * rhs.x + self.col1 * rhs.y + self.col2 * rhs.z
    }
}
impl Mul<Mat3> for Mat3 {
    type Output = Mat3;
    fn mul(self, rhs: Mat3) -> Mat3 {
        Mat3 {
            col0: self * rhs.col0,
            col1: self * rhs.col1,
            col2: self * rhs.col2,
        }
    }
}
impl Mul<Mat3> for f32 {
    type Output = Mat3;
    fn mul(self, rhs: Mat3) -> Mat3 {
        Mat3 {
            col0: self * rhs.col0,
            col1: self * rhs.col1,
            col2: self * rhs.col2,
        }
    }
}
