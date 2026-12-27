use super::common::{NULL_AREA, WALKABLE_AREA};
use crate::math::{Box3, cross, normalize, sub, vertex};

fn triangle_slopes<'a, T: Copy + Into<f64>>(vertices: &'a [T], indices: &'a [u32]) -> impl Iterator<Item = f64> + 'a {
    indices.as_chunks::<3>().0.iter().map(|tri| {
        let v0 = vertex(vertices, tri[0] as usize);
        let v1 = vertex(vertices, tri[1] as usize);
        let v2 = vertex(vertices, tri[2] as usize);
        normalize(cross(sub(v1, v0), sub(v2, v0)))[1]
    })
}

fn walkable_threshold(slope_angle_degrees: f64) -> f64 {
    ((slope_angle_degrees / 180.0) * std::f64::consts::PI).cos()
}

/// Marks triangles no steeper than `walkable_slope_angle` degrees as [`WALKABLE_AREA`].
pub fn mark_walkable_triangles<T: Copy + Into<f64>>(
    vertices: &[T],
    indices: &[u32],
    areas: &mut [u8],
    walkable_slope_angle: f64,
) {
    let threshold = walkable_threshold(walkable_slope_angle);
    for (area, slope) in areas.iter_mut().zip(triangle_slopes(vertices, indices)) {
        if slope > threshold {
            *area = WALKABLE_AREA;
        }
    }
}

/// Sets triangles steeper than `walkable_slope_angle` degrees to [`NULL_AREA`].
pub fn clear_unwalkable_triangles<T: Copy + Into<f64>>(
    vertices: &[T],
    indices: &[u32],
    areas: &mut [u8],
    walkable_slope_angle: f64,
) {
    let threshold = walkable_threshold(walkable_slope_angle);
    for (area, slope) in areas.iter_mut().zip(triangle_slopes(vertices, indices)) {
        if slope <= threshold {
            *area = NULL_AREA;
        }
    }
}

/// The bounds of every vertex used by `indices`.
pub fn calculate_mesh_bounds<T: Copy + Into<f64>>(vertices: &[T], indices: &[u32]) -> Box3 {
    let mut bounds =
        [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for &index in indices {
        let v = vertex(vertices, index as usize);
        for axis in 0..3 {
            bounds[axis] = bounds[axis].min(v[axis]);
            bounds[axis + 3] = bounds[axis + 3].max(v[axis]);
        }
    }
    bounds
}
