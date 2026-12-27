//! The few vector operations navcat needs, on plain arrays.
//!
//! Everything is `f64` and evaluates in the same order as the `math` npm package, so that results match the
//! TypeScript implementation bit for bit.

pub type Vec2 = [f64; 2];
pub type Vec3 = [f64; 3];
/// `[min_x, min_y, min_z, max_x, max_y, max_z]`
pub type Box3 = [f64; 6];

pub(crate) const EPSILON: f64 = 1e-6;

#[inline(always)]
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline(always)]
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline(always)]
pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// `a + b * s`
#[inline(always)]
pub fn scale_and_add(a: Vec3, b: Vec3, s: f64) -> Vec3 {
    [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s]
}

#[inline(always)]
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline(always)]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

#[inline(always)]
pub fn length(a: Vec3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

#[inline(always)]
pub fn normalize(a: Vec3) -> Vec3 {
    let mut len = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    if len > 0.0 {
        len = 1.0 / len.sqrt();
    }
    [a[0] * len, a[1] * len, a[2] * len]
}

#[inline(always)]
pub fn distance_sqr(a: Vec3, b: Vec3) -> f64 {
    let d = sub(b, a);
    d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
}

#[inline(always)]
pub fn distance(a: Vec3, b: Vec3) -> f64 {
    distance_sqr(a, b).sqrt()
}

#[inline(always)]
pub fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]
}

#[inline(always)]
pub fn min3(a: Vec3, b: Vec3) -> Vec3 {
    [a[0].min(b[0]), a[1].min(b[1]), a[2].min(b[2])]
}

#[inline(always)]
pub fn max3(a: Vec3, b: Vec3) -> Vec3 {
    [a[0].max(b[0]), a[1].max(b[1]), a[2].max(b[2])]
}

/// Approximate equality, relative for large values and absolute for small ones.
#[inline(always)]
pub fn equals(a: Vec3, b: Vec3) -> bool {
    let near = |a: f64, b: f64| (a - b).abs() <= EPSILON * 1f64.max(a.abs()).max(b.abs());
    near(a[0], b[0]) && near(a[1], b[1]) && near(a[2], b[2])
}

/// `max(min, min(max, v))`. Unlike [`f64::clamp`] this doesn't panic when `min > max`.
#[inline(always)]
pub fn clamp(v: f64, min: f64, max: f64) -> f64 {
    min.max(max.min(v))
}

#[inline(always)]
pub fn is_finite(a: Vec3) -> bool {
    a[0].is_finite() && a[1].is_finite() && a[2].is_finite()
}

/// `Math.round`: halves round towards positive infinity.
#[inline(always)]
pub(crate) fn js_round(v: f64) -> f64 {
    let floor = v.floor();
    if v - floor >= 0.5 { floor + 1.0 } else { floor }
}

#[inline(always)]
pub fn boxes_intersect(a: &Box3, b: &Box3) -> bool {
    a[0] <= b[3] && a[3] >= b[0] && a[1] <= b[4] && a[4] >= b[1] && a[2] <= b[5] && a[5] >= b[2]
}

/// Reads vertex `index` from a flat `[x, y, z, x, y, z, ...]` buffer of `f32` or `f64`.
#[inline(always)]
pub(crate) fn vertex<T: Copy + Into<f64>>(vertices: &[T], index: usize) -> Vec3 {
    let v = &vertices[index * 3..index * 3 + 3];
    [v[0].into(), v[1].into(), v[2].into()]
}
