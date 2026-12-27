use std::{
    ops::{Add, Div, Mul, Sub},
    simd::{StdFloat, f32x32},
};

pub fn remap<T: Sub<Output = T> + Div<Output = T> + Mul<Output = T> + Add<Output = T> + Copy>(
    from_source: T,
    to_source: T,
    from_dest: T,
    to_dest: T,
    value: T,
) -> T {
    fn to_0_1_range<
        T: Sub<Output = T> + Div<Output = T> + Mul<Output = T> + Add<Output = T> + Copy,
    >(
        from_source: T,
        to_source: T,
        value: T,
    ) -> T {
        (value - from_source) / (to_source - from_source)
    }
    fn from_0_1_range<
        T: Sub<Output = T> + Div<Output = T> + Mul<Output = T> + Add<Output = T> + Copy,
    >(
        value: T,
        from_dest: T,
        to_dest: T,
    ) -> T {
        value * (to_dest - from_dest) + from_dest
    }

    from_0_1_range(
        to_0_1_range(from_source, to_source, value),
        from_dest,
        to_dest,
    )
}

pub fn tan_f32x32(v: f32x32) -> f32x32 {
    v.sin() / v.cos()
}

#[cfg(test)]
mod tests {
    use std::fmt::Debug;

    use super::*;

    #[test]
    fn test_remap() {
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, 0.0), 2.5);
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, 5.0), (5.0 / 4.0) * 3.0);
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, 20.0), 7.5);
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, 30.0), 10.0);
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, -20.0), -2.5);
        assert_eq!(remap(-10.0, 10.0, 0.0, 5.0, -30.0), -5.0);
    }
}
