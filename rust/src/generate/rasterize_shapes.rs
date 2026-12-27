//! Rasterizes solid shapes straight into a heightfield, without triangulating them.

use super::context::BuildContext;
use super::heightfield::Heightfield;
use crate::math::{Box3, Vec3, boxes_intersect, clamp, cross, dot, normalize, sub};

const EPSILON: f64 = 0.00001;

/// A vertical interval, bottom then top.
type YSpan = [f64; 2];

/// The xz bounds of a cell, and the height its vertical rays start from.
#[derive(Clone, Copy)]
struct Cell {
    min_x: f64,
    min_z: f64,
    max_x: f64,
    max_z: f64,
    base_y: f64,
}

impl Cell {
    /// Corners in the order (min, min), (max, min), (min, max), (max, max).
    fn corners(&self) -> [Vec3; 4] {
        let y = self.base_y;
        [
            [self.min_x, y, self.min_z],
            [self.max_x, y, self.min_z],
            [self.min_x, y, self.max_z],
            [self.max_x, y, self.max_z],
        ]
    }

    /// The point in the cell nearest to `p` in xz, at the base of the cell.
    fn closest(&self, p: Vec3) -> Vec3 {
        [clamp(p[0], self.min_x, self.max_x), self.base_y, clamp(p[2], self.min_z, self.max_z)]
    }
}

/// `a * x = b` planes with the normal in the first three components.
type Plane = [f64; 4];

#[inline(always)]
fn normal(plane: &Plane) -> Vec3 {
    [plane[0], plane[1], plane[2]]
}

fn plane(normal: Vec3, point: Vec3) -> Plane {
    [normal[0], normal[1], normal[2], normal[0] * point[0] + normal[1] * point[1] + normal[2] * point[2]]
}

#[inline(always)]
fn merge(a: Option<YSpan>, b: Option<YSpan>) -> Option<YSpan> {
    match (a, b) {
        (Some(a), Some(b)) => Some([a[0].min(b[0]), a[1].max(b[1])]),
        (a, b) => a.or(b),
    }
}

/// Grows a span to include heights, starting out empty.
struct Extent(f64, f64);

impl Extent {
    const EMPTY: Self = Self(f64::INFINITY, f64::NEG_INFINITY);

    #[inline(always)]
    fn add(&mut self, y: f64) {
        self.0 = self.0.min(y);
        self.1 = self.1.max(y);
    }

    fn span(&self) -> Option<YSpan> {
        (self.0 <= self.1).then_some([self.0, self.1])
    }

    /// Includes the points where a segment crosses the sides of the cell.
    #[inline]
    fn add_segment_crossings(&mut self, cell: &Cell, a: Vec3, b: Vec3) {
        let d = sub(b, a);
        let crosses = |from: f64, to: f64, slab: f64| (from < slab && to > slab) || (from > slab && to < slab);
        if d[0].abs() > EPSILON {
            for slab in [cell.min_x, cell.max_x] {
                if crosses(a[0], a[0] + d[0], slab) {
                    let t = (slab - a[0]) / d[0];
                    let z = a[2] + d[2] * t;
                    if z >= cell.min_z && z <= cell.max_z {
                        self.add(a[1] + d[1] * t);
                    }
                }
            }
        }
        if d[2].abs() > EPSILON {
            for slab in [cell.min_z, cell.max_z] {
                if crosses(a[2], a[2] + d[2], slab) {
                    let t = (slab - a[2]) / d[2];
                    let x = a[0] + d[0] * t;
                    if x >= cell.min_x && x <= cell.max_x {
                        self.add(a[1] + d[1] * t);
                    }
                }
            }
        }
    }
}

pub fn rasterize_sphere(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    center: Vec3,
    radius: f64,
    area: u8,
    merge_threshold: i32,
) {
    ctx.time("RASTERIZE_SPHERE", |_| {
        let bounds = capsule_bounds(center, center, radius);
        rasterize_shape(heightfield, bounds, area, merge_threshold, |cell| {
            intersect_sphere(cell, center, radius * radius)
        });
    });
}

pub fn rasterize_capsule(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    start: Vec3,
    end: Vec3,
    radius: f64,
    area: u8,
    merge_threshold: i32,
) {
    ctx.time("RASTERIZE_CAPSULE", |_| {
        let side = CylinderSide::new(start, end, radius);
        rasterize_shape(heightfield, capsule_bounds(start, end, radius), area, merge_threshold, |cell| {
            let ends =
                merge(intersect_sphere(cell, start, side.radius_sqr), intersect_sphere(cell, end, side.radius_sqr));
            side.intersect_slabs(cell, ends)
        });
    });
}

pub fn rasterize_cylinder(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    start: Vec3,
    end: Vec3,
    radius: f64,
    area: u8,
    merge_threshold: i32,
) {
    ctx.time("RASTERIZE_CYLINDER", |_| {
        let side = CylinderSide::new(start, end, radius);
        rasterize_shape(heightfield, capsule_bounds(start, end, radius), area, merge_threshold, |cell| {
            let ends = merge(side.intersect_ray(cell.closest(start)), side.intersect_ray(cell.closest(end)));
            let mut span = side.intersect_slabs(cell, ends);

            // The caps. A horizontal cylinder has vertical caps, which no vertical ray hits.
            let axis = side.axis;
            if axis[1] * axis[1] > EPSILON {
                let [c0, c1, c2, c3] = cell.corners();
                let corners = [c0, c1, c3, c2];
                let on_plane = |center: Vec3| {
                    let d = dot(axis, center);
                    corners.map(|c| [c[0], c[1] + (d - dot(axis, c)) / axis[1], c[2]])
                };
                let (start_rect, end_rect) = (on_plane(start), on_plane(end));
                for i in 0..4 {
                    let j = (i + 1) % 4;
                    span = merge(span, intersect_cap_edge(start, side.radius_sqr, start_rect[i], start_rect[j]));
                    span = merge(span, intersect_cap_edge(end, side.radius_sqr, end_rect[i], end_rect[j]));
                }
            }
            span
        });
    });
}

/// Rasterizes a box given by its center and the vectors from the center to three of its faces.
pub fn rasterize_box(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    center: Vec3,
    half_edges: [Vec3; 3],
    area: u8,
    merge_threshold: i32,
) {
    /// Pairs of corners that differ in one half edge.
    const EDGES: [[usize; 2]; 12] =
        [[0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6], [3, 7], [4, 5], [4, 6], [5, 7], [6, 7]];

    ctx.time("RASTERIZE_BOX", |_| {
        let [e0, e1, e2] = half_edges;
        let corners: [Vec3; 8] = std::array::from_fn(|i| {
            let sign = |bit: usize| if i & bit != 0 { 1.0 } else { -1.0 };
            let (s0, s1, s2) = (sign(1), sign(2), sign(4));
            std::array::from_fn(|axis| center[axis] + s0 * e0[axis] + s1 * e1[axis] + s2 * e2[axis])
        });
        let planes: [Plane; 6] = std::array::from_fn(|i| {
            let (sign, corner) = if i < 3 { (-1.0, corners[0]) } else { (1.0, corners[7]) };
            plane(normalize(half_edges[i % 3]).map(|n| sign * n), corner)
        });

        rasterize_shape(heightfield, points_bounds(&corners), area, merge_threshold, |cell| {
            let mut extent = Extent::EMPTY;

            for c in &corners {
                if c[0] >= cell.min_x && c[0] < cell.max_x && c[2] >= cell.min_z && c[2] < cell.max_z {
                    extent.add(c[1]);
                }
            }

            // Vertical rays from the corners of the cell.
            for p in cell.corners() {
                for (j, plane) in planes.iter().enumerate() {
                    if plane[1].abs() <= EPSILON {
                        continue;
                    }
                    let y = p[1] + (plane[3] - dot(normal(plane), p)) / plane[1];
                    let inside = planes
                        .iter()
                        .enumerate()
                        .all(|(k, other)| k == j || p[0] * other[0] + y * other[1] + p[2] * other[2] <= other[3]);
                    if inside {
                        extent.add(y);
                    }
                }
            }

            for [a, b] in EDGES {
                extent.add_segment_crossings(cell, corners[a], corners[b]);
            }
            extent.span()
        });
    });
}

/// Rasterizes a convex triangle mesh.
pub fn rasterize_convex(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    area: u8,
    merge_threshold: i32,
) {
    ctx.time("RASTERIZE_CONVEX", |_| {
        let faces: Vec<Face> = triangles.iter().map(|t| Face::new(t.map(|i| vertices[i as usize]))).collect();
        rasterize_shape(heightfield, points_bounds(vertices), area, merge_threshold, |cell| {
            let mut extent = Extent::EMPTY;
            for face in &faces {
                face.intersect(cell, &mut extent);
            }
            extent.span()
        });
    });
}

fn points_bounds(points: &[Vec3]) -> Box3 {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in points {
        for axis in 0..3 {
            b[axis] = b[axis].min(p[axis]);
            b[axis + 3] = b[axis + 3].max(p[axis]);
        }
    }
    b
}

fn capsule_bounds(start: Vec3, end: Vec3, radius: f64) -> Box3 {
    let min = |axis: usize| start[axis].min(end[axis]) - radius;
    let max = |axis: usize| start[axis].max(end[axis]) + radius;
    [min(0), min(1), min(2), max(0), max(1), max(2)]
}

/// Adds a span to every cell within `bounds` that `intersect` finds a vertical interval for.
fn rasterize_shape(
    heightfield: &mut Heightfield,
    bounds: Box3,
    area: u8,
    merge_threshold: i32,
    intersect: impl Fn(&Cell) -> Option<YSpan>,
) {
    let hb = heightfield.bounds;
    if !boxes_intersect(&hb, &bounds) {
        return;
    }

    let (min_x, min_z) = (bounds[0].max(hb[0]), bounds[2].max(hb[2]));
    let (max_x, max_z) = (bounds[3].min(hb[3]), bounds[5].min(hb[5]));
    if max_x <= min_x || bounds[4] <= bounds[1] || max_z <= min_z {
        return;
    }

    let cs = heightfield.cell_size;
    let ics = 1.0 / cs;
    let ich = 1.0 / heightfield.cell_height;
    let x0 = ((min_x - hb[0]) * ics).floor() as usize;
    let z0 = ((min_z - hb[2]) * ics).floor() as usize;
    let x1 = (((max_x - hb[0]) * ics).floor() as usize).min(heightfield.width.saturating_sub(1));
    let z1 = (((max_z - hb[2]) * ics).floor() as usize).min(heightfield.height.saturating_sub(1));

    for x in x0..=x1 {
        for z in z0..=z1 {
            let cell_x = x as f64 * cs + hb[0];
            let cell_z = z as f64 * cs + hb[2];
            let cell = Cell { min_x: cell_x, min_z: cell_z, max_x: cell_x + cs, max_z: cell_z + cs, base_y: hb[1] };
            let Some([bottom, top]) = intersect(&cell) else { continue };
            // Skip parts of the shape below the heightfield.
            if top < hb[1] {
                continue;
            }
            let min = ((bottom - hb[1]) * ich).floor();
            let max = ((top - hb[1]) * ich).ceil();
            if min != max {
                heightfield.add_clamped_span(x, z, min, max, area, merge_threshold);
            }
        }
    }
}

fn intersect_sphere(cell: &Cell, center: Vec3, radius_sqr: f64) -> Option<YSpan> {
    let m = sub(cell.closest(center), center);
    let b = m[1];
    let c = m[0] * m[0] + m[1] * m[1] + m[2] * m[2] - radius_sqr;
    if c > 0.0 && b > 0.0 {
        return None;
    }
    let discriminant = b * b - c;
    if discriminant < 0.0 {
        return None;
    }
    let root = discriminant.sqrt();
    let t_min = (-b - root).max(0.0);
    Some([cell.base_y + t_min, cell.base_y + (-b + root)])
}

/// The curved side of a cylinder.
struct CylinderSide {
    start: Vec3,
    end: Vec3,
    axis: Vec3,
    radius_sqr: f64,
}

impl CylinderSide {
    fn new(start: Vec3, end: Vec3, radius: f64) -> Self {
        Self { start, end, axis: sub(end, start), radius_sqr: radius * radius }
    }

    /// Where the vertical line through `point` is inside the cylinder.
    ///
    /// Based on Christer Ericson's "Real-Time Collision Detection".
    fn intersect_ray(&self, point: Vec3) -> Option<YSpan> {
        let d = self.axis;
        let m = sub(point, self.start);
        let md = dot(m, d);
        let nd = d[1];
        let dd = dot(d, d);
        let mn = m[1];
        let a = dd - nd * nd;
        let k = dot(m, m) - self.radius_sqr;
        let c = dd * k - md * md;
        if a.abs() < EPSILON {
            // The line is parallel to the axis: either outside, or it goes through both caps.
            if c > 0.0 {
                return None;
            }
            let (t1, t2) = (-mn, nd - mn);
            return Some([point[1] + t1.min(t2), point[1] + t1.max(t2)]);
        }
        let b = dd * mn - nd * md;
        let discriminant = b * b - a * c;
        if discriminant < 0.0 {
            return None;
        }
        let root = discriminant.sqrt();

        // Move intersections beyond either end onto the cap.
        let on_side_or_cap = |t: f64| {
            if md + t * nd < 0.0 {
                let t = -md / nd;
                (k + t * (2.0 * mn + t) <= 0.0).then_some(t)
            } else if md + t * nd > dd {
                let t = (dd - md) / nd;
                (k + dd - 2.0 * md + t * (2.0 * (mn - nd) + t) <= 0.0).then_some(t)
            } else {
                Some(t)
            }
        };
        let t1 = on_side_or_cap((-b - root) / a)?;
        let t2 = on_side_or_cap((-b + root) / a)?;
        Some([point[1] + t1.min(t2), point[1] + t1.max(t2)])
    }

    /// Extends `span` with the lines through the points where the axis crosses the sides of the cell.
    fn intersect_slabs(&self, cell: &Cell, mut span: Option<YSpan>) -> Option<YSpan> {
        let Self { start, end, axis, .. } = *self;
        if axis[0] * axis[0] + axis[2] * axis[2] <= EPSILON {
            return span;
        }
        let at_x = |x: f64| {
            let t = (x - start[0]) / axis[0];
            self.intersect_ray([x, cell.base_y, clamp(start[2] + t * axis[2], cell.min_z, cell.max_z)])
        };
        let at_z = |z: f64| {
            let t = (z - start[2]) / axis[2];
            self.intersect_ray([clamp(start[0] + t * axis[0], cell.min_x, cell.max_x), cell.base_y, z])
        };
        if start[0].min(end[0]) < cell.min_x {
            span = merge(span, at_x(cell.min_x));
        }
        if start[0].max(end[0]) > cell.max_x {
            span = merge(span, at_x(cell.max_x));
        }
        if start[2].min(end[2]) < cell.min_z {
            span = merge(span, at_z(cell.min_z));
        }
        if start[2].max(end[2]) > cell.max_z {
            span = merge(span, at_z(cell.max_z));
        }
        span
    }
}

/// The heights where a segment in the plane of a cylinder cap is inside the cap.
fn intersect_cap_edge(center: Vec3, radius_sqr: f64, a: Vec3, b: Vec3) -> Option<YSpan> {
    let m = sub(a, center);
    let d = sub(b, a);
    let dl = dot(d, d);
    let b = dot(m, d) / dl;
    let c = (dot(m, m) - radius_sqr) / dl;
    let discriminant = b * b - c;
    if discriminant <= EPSILON {
        return None;
    }
    let root = discriminant.sqrt();
    let (t1, t2) = (-b - root, -b + root);
    if t1 > 1.0 || t2 < 0.0 {
        return None;
    }
    let y1 = a[1] + t1.max(0.0) * d[1];
    let y2 = a[1] + t2.min(1.0) * d[1];
    Some([y1.min(y2), y1.max(y2)])
}

/// A triangle of a convex mesh.
struct Face {
    vertices: [Vec3; 3],
    /// the plane of the triangle, then two planes that give the barycentric coordinates of a point
    planes: [Plane; 3],
    /// min x, min z, max x, max z
    bounds: [f64; 4],
}

impl Face {
    fn new(vertices: [Vec3; 3]) -> Self {
        let [a, b, c] = vertices;
        let face = plane(cross(sub(b, a), sub(c, a)), a);
        let barycentric = |edge: Vec3, on_edge: Vec3, opposite: Vec3| {
            let p = plane(cross(normal(&face), edge), on_edge);
            let scale = 1.0 / (opposite[0] * p[0] + opposite[1] * p[1] + opposite[2] * p[2] - p[3]);
            p.map(|v| v * scale)
        };
        Self {
            vertices,
            planes: [face, barycentric(sub(c, b), b, a), barycentric(sub(a, c), c, b)],
            bounds: [
                a[0].min(b[0]).min(c[0]),
                a[2].min(b[2]).min(c[2]),
                a[0].max(b[0]).max(c[0]),
                a[2].max(b[2]).max(c[2]),
            ],
        }
    }

    fn intersect(&self, cell: &Cell, extent: &mut Extent) {
        let b = &self.bounds;
        if b[0] > cell.max_x || b[2] < cell.min_x || b[1] > cell.max_z || b[3] < cell.min_z {
            return;
        }
        let [face, u_plane, v_plane] = &self.planes;
        if face[1].abs() < EPSILON {
            return;
        }

        for i in 0..3 {
            let v = self.vertices[i];
            if v[0] >= cell.min_x && v[0] <= cell.max_x && v[2] >= cell.min_z && v[2] <= cell.max_z {
                extent.add(v[1]);
            }
            extent.add_segment_crossings(cell, v, self.vertices[(i + 1) % 3]);
        }

        // Vertical rays from the corners of the cell.
        for p in cell.corners() {
            let y = p[1] + (face[3] - dot(normal(face), p)) / face[1];
            let s = [p[0], y, p[2]];
            let u = dot(s, normal(u_plane)) - u_plane[3];
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let v = dot(s, normal(v_plane)) - v_plane[3];
            if v < 0.0 || 1.0 - u - v < 0.0 {
                continue;
            }
            extent.add(y);
        }
    }
}
