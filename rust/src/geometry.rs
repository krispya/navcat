//! 2D geometry on the xz plane.

use crate::math::{Vec2, Vec3, add, dot, scale, sub};

const EPS: f64 = 1e-6;

/// Where the closest point to `p` lies on the segment from `a` to `b`, from 0 to 1.
#[inline(always)]
fn closest_t(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let (abx, abz) = (b[0] - a[0], b[2] - a[2]);
    let d = abx * abx + abz * abz;
    let mut t = abx * (p[0] - a[0]) + abz * (p[2] - a[2]);
    if d > 0.0 {
        t /= d;
    }
    t.clamp(0.0, 1.0)
}

/// The closest point to `p` on the segment from `a` to `b`, with the height of `a`.
#[inline]
pub fn closest_pt_seg_2d(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let t = closest_t(p, a, b);
    [a[0] + t * (b[0] - a[0]), a[1], a[2] + t * (b[2] - a[2])]
}

/// The squared distance from `p` to the segment from `a` to `b`, and where the closest point lies on it.
#[inline(always)]
pub fn distance_pt_seg_sqr_2d(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let t = closest_t(p, a, b);
    let dx = a[0] + t * (b[0] - a[0]) - p[0];
    let dz = a[2] + t * (b[2] - a[2]) - p[2];
    (dx * dx + dz * dz, t)
}

/// The squared distance from `p` to the segment from `a` to `b` in 3D.
#[inline]
pub fn distance_pt_seg(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = sub(b, a);
    let d = dot(ab, ab);
    let mut t = dot(ab, sub(p, a));
    if d > 0.0 {
        t /= d;
    }
    let to_closest = sub(add(a, scale(ab, t.clamp(0.0, 1.0))), p);
    dot(to_closest, to_closest)
}

/// Whether `p` is inside a polygon or on its outline.
///
/// Which edges are next to `p` is hard to predict, so this avoids branches.
#[inline]
pub fn point_in_poly(p: Vec3, vertices: &[Vec3]) -> bool {
    let len = vertices.len();
    let [x, _, z] = p;
    let mut inside = false;
    let mut on_outline = false;
    let mut j = len.wrapping_sub(1);
    for (i, &[xi, _, zi]) in vertices.iter().enumerate() {
        let [xj, _, zj] = vertices[j];
        let side = (zi - zj) * (x - xi) - (xi - xj) * (z - zi);
        let up = (z >= zj) & (z < zi);
        let down = (z > zi) & (z <= zj);
        let between = (x >= xj) & (x <= xi) | (x >= xi) & (x <= xj);
        on_outline |= (up | down) & (side == 0.0) | (z == zi) & (z == zj) & between;
        let mut crosses = up & (side > 0.0) | down & (side < 0.0);
        if crosses && z == zj {
            // The ray passes through vertex j. Only count it if the outline continues in the same direction.
            let before = vertices[if j == 0 { len - 1 } else { j - 1 }][2];
            crosses = if up { z > before } else { z < before };
        }
        inside ^= crosses;
        j = i;
    }
    inside | on_outline
}

/// The squared distance from `p` to the outline of a polygon, negative when `p` is inside.
pub fn dist_to_poly(vertices: &[Vec3], p: Vec3) -> f64 {
    let mut min = f64::MAX;
    let mut inside = false;
    let Some(mut previous) = vertices.last() else { return min };
    for v in vertices {
        if (v[2] > p[2]) != (previous[2] > p[2])
            && p[0] < (previous[0] - v[0]) * (p[2] - v[2]) / (previous[2] - v[2]) + v[0]
        {
            inside = !inside;
        }
        min = min.min(distance_pt_seg_sqr_2d(p, *previous, *v).0);
        previous = v;
    }
    if inside { -min } else { min }
}

/// The width of a convex polygon at its narrowest.
pub fn poly_min_extent(vertices: &[Vec3]) -> f64 {
    let len = vertices.len();
    let mut min = f64::MAX;
    for i in 0..len {
        let n = (i + 1) % len;
        let mut max: f64 = 0.0;
        for (j, &v) in vertices.iter().enumerate() {
            if j != i && j != n {
                max = max.max(distance_pt_seg_sqr_2d(v, vertices[i], vertices[n]).0);
            }
        }
        min = min.min(max);
    }
    min.sqrt()
}

/// The height of a triangle at the position of `p`, if it is inside.
#[inline]
pub fn closest_height_point_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f64> {
    let ac = sub(c, a);
    let ab = sub(b, a);
    let (x, z) = (p[0] - a[0], p[2] - a[2]);

    let mut denominator = ac[0] * ab[2] - ac[2] * ab[0];
    if denominator.abs() < EPS {
        return None;
    }
    let mut u = ab[2] * x - ab[0] * z;
    let mut v = ac[0] * z - ac[2] * x;
    if denominator < 0.0 {
        denominator = -denominator;
        u = -u;
        v = -v;
    }
    (u >= 0.0 && v >= 0.0 && u + v <= denominator).then(|| a[1] + (ac[1] * u + ab[1] * v) / denominator)
}

/// Twice the signed area of a triangle, positive when `c` is to the left of `ab`.
#[inline(always)]
pub fn tri_area_2d(a: Vec3, b: Vec3, c: Vec3) -> f64 {
    (c[0] - a[0]) * (b[2] - a[2]) - (b[0] - a[0]) * (c[2] - a[2])
}

/// The intersection of the lines through `ab` and `cd`, as positions along both. `None` when they are parallel.
#[inline]
pub fn intersect_lines_2d(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Option<(f64, f64)> {
    let (abx, abz) = (b[0] - a[0], b[2] - a[2]);
    let (dcx, dcz) = (d[0] - c[0], d[2] - c[2]);
    let (acx, acz) = (a[0] - c[0], a[2] - c[2]);
    let denominator = dcz * abx - dcx * abz;
    if denominator.abs() < 1e-12 {
        return None;
    }
    Some(((dcx * acz - dcz * acx) / denominator, (abx * acz - abz * acx) / denominator))
}

/// The intersection of the segments `ab` and `cd`, as positions along both.
#[inline]
pub fn intersect_seg_seg_2d(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Option<(f64, f64)> {
    let (s, t) = intersect_lines_2d(a, b, c, d)?;
    ((0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t)).then_some((s, t))
}

/// The part of a segment inside a convex polygon.
#[derive(Clone, Copy, Debug)]
pub struct SegmentPolyIntersection {
    pub t_min: f64,
    pub t_max: f64,
    /// the edge the segment enters through
    pub edge_min: Option<usize>,
    /// the edge the segment leaves through
    pub edge_max: Option<usize>,
}

/// Clips a segment to a convex polygon.
///
/// Which edges are crossed is hard to predict, so this avoids branches.
#[inline]
pub fn intersect_segment_poly_2d(start: Vec3, end: Vec3, vertices: &[Vec3]) -> Option<SegmentPolyIntersection> {
    let (dir_x, dir_z) = (end[0] - start[0], end[2] - start[2]);
    let (mut t_min, mut t_max) = (0.0, 1.0);
    let (mut edge_min, mut edge_max) = (usize::MAX, usize::MAX);
    let mut is_outside = false;

    let mut j = vertices.len().checked_sub(1)?;
    let mut p = vertices[j];
    for (i, &v) in vertices.iter().enumerate() {
        let (edge_x, edge_z) = (v[0] - p[0], v[2] - p[2]);
        let n = edge_z * (start[0] - p[0]) - edge_x * (start[2] - p[2]);
        let d = dir_z * edge_x - dir_x * edge_z;
        let t = n / d;
        let is_parallel = d.abs() < EPS;
        is_outside |= is_parallel & (n < 0.0);
        let enters = !is_parallel & (d < 0.0) & (t > t_min);
        let leaves = !is_parallel & (d >= 0.0) & (t < t_max);
        t_min = if enters { t } else { t_min };
        edge_min = if enters { j } else { edge_min };
        t_max = if leaves { t } else { t_max };
        edge_max = if leaves { j } else { edge_max };
        j = i;
        p = v;
    }
    if is_outside || t_min > t_max {
        return None;
    }
    let edge = |edge: usize| (edge != usize::MAX).then_some(edge);
    Some(SegmentPolyIntersection { t_min, t_max, edge_min: edge(edge_min), edge_max: edge(edge_max) })
}

/// Whether two convex polygons overlap.
pub fn overlap_poly_poly_2d(a: &[Vec3], b: &[Vec3]) -> bool {
    !has_separating_edge(a, a, b) && !has_separating_edge(b, a, b)
}

fn has_separating_edge(edges: &[Vec3], a: &[Vec3], b: &[Vec3]) -> bool {
    const TOLERANCE: f64 = 1e-4;
    let project = |normal: Vec2, vertices: &[Vec3]| {
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for v in vertices {
            let d = normal[0] * v[0] + normal[1] * v[2];
            min = min.min(d);
            max = max.max(d);
        }
        (min, max)
    };
    let Some(mut previous) = edges.last() else { return false };
    edges.iter().any(|v| {
        let normal = [v[2] - previous[2], -(v[0] - previous[0])];
        previous = v;
        let (a_min, a_max) = project(normal, a);
        let (b_min, b_max) = project(normal, b);
        a_min + TOLERANCE > b_max || a_max - TOLERANCE < b_min
    })
}

/// A random point in a convex polygon with at least 3 vertices, for random numbers `s` and `t` in `0..1`.
pub fn random_point_in_convex_poly(vertices: &[Vec3], s: f64, t: f64) -> Vec3 {
    let area = |i: usize| tri_area_2d(vertices[0], vertices[i - 1], vertices[i]);
    let mut area_sum = 0.0;
    for i in 2..vertices.len() {
        area_sum += area(i).max(0.001);
    }

    // Pick a triangle, weighted by area.
    let threshold = s * area_sum;
    let mut sum = 0.0;
    let mut u = 1.0;
    let mut triangle = vertices.len() - 1;
    for i in 2..vertices.len() {
        let area = area(i);
        if threshold >= sum && threshold < sum + area {
            u = (threshold - sum) / area;
            triangle = i;
            break;
        }
        sum += area;
    }

    let v = t.sqrt();
    let (a, b, c) = (1.0 - v, (1.0 - u) * v, u * v);
    let (pa, pb, pc) = (vertices[0], vertices[triangle - 1], vertices[triangle]);
    [a * pa[0] + b * pb[0] + c * pc[0], a * pa[1] + b * pb[1] + c * pc[1], a * pa[2] + b * pb[2] + c * pc[2]]
}
