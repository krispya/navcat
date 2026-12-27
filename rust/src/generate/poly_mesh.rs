use super::common::{BORDER_VERTEX, MESH_NULL_IDX, MULTIPLE_REGS};
use super::context::BuildContext;
use super::contours::ContourSet;
use super::planar::{Point, area2, intersects, intersects_properly, is_left, is_left_or_on, next, prev};
use crate::math::Box3;

/// Vertices this close along y are the same, in voxels.
const VERTEX_Y_TOLERANCE: i32 = 2;

/// Convex polygons that cover the walkable space, in voxels.
#[derive(Clone, Debug)]
pub struct PolyMesh {
    pub vertices: Vec<[i32; 3]>,
    /// `max_vertices_per_poly` vertex indices for each polygon, padded with [`MESH_NULL_IDX`]
    pub polys: Vec<u32>,
    pub regions: Vec<u16>,
    pub areas: Vec<u8>,
    pub flags: Vec<u32>,
    pub max_vertices_per_poly: usize,
    pub bounds: Box3,
    pub width: usize,
    pub height: usize,
    pub cell_size: f64,
    pub cell_height: f64,
    pub border_size: usize,
    pub max_edge_error: f64,
}

impl PolyMesh {
    #[inline]
    pub fn poly_count(&self) -> usize {
        self.regions.len()
    }

    /// The vertex indices of a polygon.
    #[inline]
    pub fn poly(&self, index: usize) -> &[u32] {
        let nvp = self.max_vertices_per_poly;
        used(&self.polys[index * nvp..(index + 1) * nvp])
    }
}

/// The part of a polygon before the padding.
#[inline(always)]
fn used(poly: &[u32]) -> &[u32] {
    let len = poly.iter().position(|&v| v == MESH_NULL_IDX).unwrap_or(poly.len());
    &poly[..len]
}

/// Finds vertices by position, with some tolerance along y.
struct VertexMap {
    buckets: Vec<u32>,
    next: Vec<u32>,
}

impl VertexMap {
    fn new(capacity: usize) -> Self {
        Self { buckets: vec![u32::MAX; capacity.next_power_of_two().max(16)], next: Vec::with_capacity(capacity) }
    }

    /// Returns the first vertex added near `v`, or adds it.
    fn get_or_add(&mut self, v: [i32; 3], vertices: &mut Vec<[i32; 3]>) -> u32 {
        let hash = (v[0] as u32).wrapping_mul(0x8da6_b343) ^ (v[2] as u32).wrapping_mul(0xd816_3841);
        let bucket = (hash ^ hash >> 15) as usize & (self.buckets.len() - 1);
        let mut link = &mut self.buckets[bucket];
        while *link != u32::MAX {
            let index = *link;
            let other = vertices[index as usize];
            if other[0] == v[0] && other[2] == v[2] && (other[1] - v[1]).abs() <= VERTEX_Y_TOLERANCE {
                return index;
            }
            link = &mut self.next[index as usize];
        }
        let index = vertices.len() as u32;
        *link = index;
        self.next.push(u32::MAX);
        vertices.push(v);
        index
    }
}

/// A vertex of a polygon that is being triangulated.
#[derive(Clone, Copy)]
struct Corner {
    point: Point,
    index: u32,
    /// whether the triangle with the vertices before and after this one lies inside the polygon
    is_ear: bool,
}

#[derive(Default)]
struct Triangulator {
    corners: Vec<Corner>,
    triangles: Vec<[u32; 3]>,
}

impl Triangulator {
    /// Fills `triangles` by clipping ears, the ones with the shortest cut first. Returns false when the polygon
    /// overlaps itself, in which case only part of it is covered.
    fn triangulate(&mut self, points: impl Iterator<Item = Point>) -> bool {
        let corners = &mut self.corners;
        self.triangles.clear();
        corners.clear();
        corners.extend(points.enumerate().map(|(i, point)| Corner { point, index: i as u32, is_ear: false }));

        for i in 0..corners.len() {
            let i1 = next(i, corners.len());
            let i2 = next(i1, corners.len());
            corners[i1].is_ear = is_diagonal(corners, i, i2);
        }

        while corners.len() > 3 {
            let len = corners.len();
            let cut_length = |a: usize, b: usize| {
                let (a, b) = (corners[a].point, corners[b].point);
                let (dx, dz) = ((b[0] - a[0]) as i64, (b[1] - a[1]) as i64);
                dx * dx + dz * dz
            };

            let mut shortest = i64::MAX;
            let mut best = None;
            for i in 0..len {
                let i1 = next(i, len);
                if corners[i1].is_ear {
                    let length = cut_length(i, next(i1, len));
                    if length < shortest {
                        shortest = length;
                        best = Some(i);
                    }
                }
            }

            if best.is_none() {
                // The contour may touch or overlap itself. Try again with a less strict test.
                for i in 0..len {
                    let i2 = next(next(i, len), len);
                    if is_loose_diagonal(corners, i, i2) {
                        let length = cut_length(i, next(i2, len));
                        if length < shortest {
                            shortest = length;
                            best = Some(i);
                        }
                    }
                }
            }

            let Some(i) = best else { return false };
            let i1 = next(i, len);
            let i2 = next(i1, len);
            self.triangles.push([corners[i].index, corners[i1].index, corners[i2].index]);
            corners.remove(i1);

            // The two vertices next to the ear have new neighbours.
            let len = corners.len();
            let i1 = if i1 >= len { 0 } else { i1 };
            let i = prev(i1, len);
            corners[i].is_ear = is_diagonal(corners, prev(i, len), i1);
            corners[i1].is_ear = is_diagonal(corners, i, next(i1, len));
        }

        if let [a, b, c] = corners[..] {
            self.triangles.push([a.index, b.index, c.index]);
        }
        true
    }
}

fn is_diagonal(corners: &[Corner], a: usize, b: usize) -> bool {
    in_cone(corners, a, b, is_left) && !crosses_edges(corners, a, b, intersects)
}

fn is_loose_diagonal(corners: &[Corner], a: usize, b: usize) -> bool {
    in_cone(corners, a, b, is_left_or_on) && !crosses_edges(corners, a, b, intersects_properly)
}

/// Whether `b` is inside the corner at `a`.
#[inline(always)]
fn in_cone(corners: &[Corner], a: usize, b: usize, is_left_convex: impl Fn(Point, Point, Point) -> bool) -> bool {
    let after = corners[next(a, corners.len())].point;
    let before = corners[prev(a, corners.len())].point;
    let (a, b) = (corners[a].point, corners[b].point);
    if is_left_or_on(before, a, after) {
        is_left_convex(a, b, before) && is_left_convex(b, a, after)
    } else {
        !(is_left_or_on(a, b, after) && is_left_or_on(b, a, before))
    }
}

/// Whether the segment between two corners meets an edge it doesn't share an end point with.
#[inline(always)]
fn crosses_edges(
    corners: &[Corner],
    a: usize,
    b: usize,
    intersects: impl Fn(Point, Point, Point, Point) -> bool,
) -> bool {
    let (p, q) = (corners[a].point, corners[b].point);
    let is_end = |c: Point| ((c[0] == p[0]) & (c[1] == p[1])) | ((c[0] == q[0]) & (c[1] == q[1]));
    let mut c = corners[corners.len() - 1].point;
    let mut c_side = area2(p, q, c);
    let mut c_is_end = is_end(c);
    for corner in corners {
        let d = corner.point;
        let d_side = area2(p, q, d);
        let d_is_end = is_end(d);
        // Most edges are completely on one side, or share an end point with the segment. Each of these alone is hard to predict,
        // but nearly every edge is one or the other, so this tests them at once.
        let on_one_side = ((c_side > 0) & (d_side > 0)) | ((c_side < 0) & (d_side < 0));
        if !(on_one_side | c_is_end | d_is_end) && intersects(p, q, c, d) {
            return true;
        }
        c = d;
        c_side = d_side;
        c_is_end = d_is_end;
    }
    false
}

/// Two polygons that can be merged into a convex one, along the edges that start at `edge_a` and `edge_b`.
#[derive(Clone, Copy)]
struct Merge {
    /// squared length of the shared edge
    value: i64,
    a: u32,
    b: u32,
    edge_a: u32,
    edge_b: u32,
}

/// Merges triangles into larger convex polygons, along the longest shared edges first.
#[derive(Default)]
struct PolyMerger {
    polys: Vec<u32>,
    /// how many vertices each polygon has
    counts: Vec<u32>,
    merges: Vec<Merge>,
    merged: Vec<u32>,
}

impl PolyMerger {
    fn clear(&mut self) {
        self.polys.clear();
        self.counts.clear();
    }

    fn push_triangle(&mut self, triangle: [u32; 3], nvp: usize) {
        self.counts.push(3);
        self.polys.extend_from_slice(&triangle);
        self.polys.extend(std::iter::repeat_n(MESH_NULL_IDX, nvp - 3));
    }

    /// Calls `on_merge(a, b)` when polygon `b` was merged into `a` and replaced by the last polygon.
    fn run(&mut self, vertices: &[[i32; 3]], nvp: usize, mut on_merge: impl FnMut(usize, usize)) {
        if nvp <= 3 {
            return;
        }

        self.merges.clear();
        let mut count = self.counts.len();
        for a in 0..count {
            for b in a + 1..count {
                self.merges.extend(find_merge(&self.polys, &self.counts, a, b, vertices, nvp));
            }
        }

        while let Some(best) =
            self.merges.iter().copied().max_by_key(|merge| (merge.value, std::cmp::Reverse((merge.a, merge.b))))
        {
            let (a, b) = (best.a as usize, best.b as usize);
            let last = count - 1;

            // Go around both polygons, starting after the shared edge.
            self.merged.clear();
            for (poly, edge) in [(a, best.edge_a as usize), (b, best.edge_b as usize)] {
                let poly = &self.polys[poly * nvp..][..self.counts[poly] as usize];
                let mut i = edge;
                for _ in 1..poly.len() {
                    i = next(i, poly.len());
                    self.merged.push(poly[i]);
                }
            }
            let length = self.merged.len();
            self.merged.resize(nvp, MESH_NULL_IDX);
            self.polys[a * nvp..(a + 1) * nvp].copy_from_slice(&self.merged);

            self.polys.copy_within(last * nvp..(last + 1) * nvp, b * nvp);
            self.polys.truncate(last * nvp);
            self.counts[a] = length as u32;
            self.counts[b] = self.counts[last];
            self.counts.truncate(last);
            count = last;
            on_merge(a, b);

            // Only merges with the changed polygons need to be found again.
            let changed = [a as u32, b as u32, last as u32];
            self.merges.retain(|merge| !changed.contains(&merge.a) && !changed.contains(&merge.b));
            for other in 0..count {
                if other == a {
                    continue;
                }
                let (polys, counts) = (&self.polys, &self.counts);
                self.merges.extend(find_merge(polys, counts, a.min(other), a.max(other), vertices, nvp));
                if b < count && other != b {
                    self.merges.extend(find_merge(polys, counts, b.min(other), b.max(other), vertices, nvp));
                }
            }
        }
    }
}

/// A merge, if two polygons share an edge and form a convex polygon without it.
fn find_merge(polys: &[u32], counts: &[u32], a: usize, b: usize, vertices: &[[i32; 3]], nvp: usize) -> Option<Merge> {
    let (len_a, len_b) = (counts[a] as usize, counts[b] as usize);
    if len_a + len_b - 2 > nvp {
        return None;
    }
    let poly_a = &polys[a * nvp..][..len_a];
    let poly_b = &polys[b * nvp..][..len_b];

    let mut shared = None;
    for i in 0..len_a {
        let (a0, a1) = (poly_a[i], poly_a[next(i, len_a)]);
        let mut b0 = poly_b[0];
        for j in 0..len_b {
            let b1 = poly_b[next(j, len_b)];
            // Comparing both ends at once is predictable: hardly any edges are the same.
            if ((a0 ^ b1) | (a1 ^ b0)) == 0 || ((a0 ^ b0) | (a1 ^ b1)) == 0 {
                shared = Some((i, j));
                break;
            }
            b0 = b1;
        }
    }
    let (edge_a, edge_b) = shared?;

    // The merged polygon has to be convex.
    let point = |v: u32| [vertices[v as usize][0], vertices[v as usize][2]];
    let is_convex = |poly: &[u32], edge: usize, other: &[u32], other_edge: usize| {
        let before = poly[(edge + poly.len() - 1) % poly.len()];
        let after = other[(other_edge + 2) % other.len()];
        is_left(point(before), point(poly[edge]), point(after))
    };
    if !is_convex(poly_a, edge_a, poly_b, edge_b) || !is_convex(poly_b, edge_b, poly_a, edge_a) {
        return None;
    }

    let (p, q) = (point(poly_a[edge_a]), point(poly_a[next(edge_a, len_a)]));
    let (dx, dz) = ((p[0] - q[0]) as i64, (p[1] - q[1]) as i64);
    let value = dx * dx + dz * dz;
    (value > 0).then_some(Merge { value, a: a as u32, b: b as u32, edge_a: edge_a as u32, edge_b: edge_b as u32 })
}

/// Triangulates the contours, and merges the triangles into convex polygons.
///
/// # Panics
/// When `max_vertices_per_poly` is less than 3.
pub fn build_poly_mesh(ctx: &mut BuildContext, contour_set: &ContourSet, max_vertices_per_poly: usize) -> PolyMesh {
    assert!(max_vertices_per_poly >= 3, "polygons need at least 3 vertices");
    let nvp = max_vertices_per_poly;

    let mut mesh = PolyMesh {
        vertices: Vec::new(),
        polys: Vec::new(),
        regions: Vec::new(),
        areas: Vec::new(),
        flags: Vec::new(),
        max_vertices_per_poly,
        bounds: contour_set.bounds,
        width: contour_set.width,
        height: contour_set.height,
        cell_size: contour_set.cell_size,
        cell_height: contour_set.cell_height,
        border_size: contour_set.border_size,
        max_edge_error: contour_set.max_error,
    };

    let vertex_count = contour_set.contours.iter().map(|contour| contour.vertices.len()).sum();
    let mut vertex_map = VertexMap::new(vertex_count);
    let mut on_border: Vec<bool> = Vec::with_capacity(vertex_count);
    let mut triangulator = Triangulator::default();
    let mut merger = PolyMerger::default();
    let mut indices = Vec::new();

    for (i, contour) in contour_set.contours.iter().enumerate() {
        if contour.vertices.len() < 3 {
            continue;
        }

        if !triangulator.triangulate(contour.vertices.iter().map(|v| [v[0], v[2]])) {
            ctx.warn(format!("Bad triangulation for contour {i}"));
        }

        indices.clear();
        for &[x, y, z, connection] in &contour.vertices {
            let index = vertex_map.get_or_add([x, y, z], &mut mesh.vertices);
            on_border.resize(mesh.vertices.len(), false);
            if connection as u32 & BORDER_VERTEX != 0 {
                on_border[index as usize] = true;
            }
            indices.push(index);
        }

        merger.clear();
        for triangle in &triangulator.triangles {
            merger.push_triangle(triangle.map(|v| indices[v as usize]), nvp);
        }
        merger.run(&mesh.vertices, nvp, |_, _| {});

        mesh.polys.extend_from_slice(&merger.polys);
        let count = merger.polys.len() / nvp;
        mesh.regions.extend(std::iter::repeat_n(contour.region, count));
        mesh.areas.extend(std::iter::repeat_n(contour.area, count));
    }

    // Remove the vertices between regions on the border of the tile.
    let mut i = 0;
    while i < mesh.vertices.len() {
        if on_border[i] && can_remove_vertex(&mesh, i as u32) {
            remove_vertex(ctx, &mut mesh, i as u32, &mut triangulator, &mut merger);
            on_border.remove(i);
        } else {
            i += 1;
        }
    }

    mesh.flags = vec![0; mesh.poly_count()];
    mesh
}

/// The edges of a polygon, as pairs of vertex indices. Starts with the edge that ends at the first vertex.
fn edges(poly: &[u32]) -> impl Iterator<Item = (u32, u32)> {
    (0..poly.len()).map(|i| (poly[prev(i, poly.len())], poly[i]))
}

fn can_remove_vertex(mesh: &PolyMesh, vertex: u32) -> bool {
    let nvp = mesh.max_vertices_per_poly;
    let mut remaining_edges = 0i32;
    // Vertices connected to the removed one, and how many polygons share the edge.
    let mut shared: Vec<(u32, u32)> = Vec::new();

    for poly in mesh.polys.chunks_exact(nvp) {
        if !poly.contains(&vertex) {
            continue;
        }
        let poly = used(poly);
        let removed = poly.iter().filter(|&&v| v == vertex).count() as i32;
        remaining_edges += poly.len() as i32 - (removed + 1);

        for (a, b) in edges(poly) {
            if a != vertex && b != vertex {
                continue;
            }
            let other = if a == vertex { b } else { a };
            match shared.iter_mut().find(|(v, _)| *v == other) {
                Some((_, count)) => *count += 1,
                None => shared.push((other, 1)),
            }
        }
    }

    // There have to be enough edges left for a polygon, and at most 2 open ones, or else the vertex joins separate
    // parts of the mesh.
    remaining_edges > 2 && shared.iter().filter(|(_, count)| *count < 2).count() <= 2
}

#[derive(Clone, Copy)]
struct HoleEdge {
    a: u32,
    b: u32,
    region: u16,
    area: u8,
}

/// Removes a vertex and the polygons that use it, and fills the hole.
fn remove_vertex(
    ctx: &mut BuildContext,
    mesh: &mut PolyMesh,
    vertex: u32,
    triangulator: &mut Triangulator,
    merger: &mut PolyMerger,
) {
    let nvp = mesh.max_vertices_per_poly;
    let mut open: Vec<HoleEdge> = Vec::new();

    let mut i = 0;
    while i < mesh.poly_count() {
        if !mesh.poly(i).contains(&vertex) {
            i += 1;
            continue;
        }
        let (region, area) = (mesh.regions[i], mesh.areas[i]);
        open.extend(edges(mesh.poly(i)).filter(|&(a, b)| a != vertex && b != vertex).map(|(a, b)| HoleEdge {
            a,
            b,
            region,
            area,
        }));

        // Replace it with the last polygon.
        let last = mesh.poly_count() - 1;
        mesh.polys.copy_within(last * nvp..(last + 1) * nvp, i * nvp);
        mesh.polys.truncate(last * nvp);
        mesh.regions.swap_remove(i);
        mesh.areas.swap_remove(i);
    }

    mesh.vertices.remove(vertex as usize);
    for v in &mut mesh.polys {
        if *v > vertex && *v != MESH_NULL_IDX {
            *v -= 1;
        }
    }
    for edge in &mut open {
        edge.a -= (edge.a > vertex) as u32;
        edge.b -= (edge.b > vertex) as u32;
    }

    // Join the edges into the outline of the hole.
    let Some(&first) = open.first() else { return };
    let mut hole = std::collections::VecDeque::from([(first.a, first.region, first.area)]);
    loop {
        let mut joined = false;
        let mut i = 0;
        while i < open.len() {
            let edge = open[i];
            if hole[0].0 == edge.b {
                hole.push_front((edge.a, edge.region, edge.area));
            } else if hole[hole.len() - 1].0 == edge.a {
                hole.push_back((edge.b, edge.region, edge.area));
            } else {
                i += 1;
                continue;
            }
            open.swap_remove(i);
            joined = true;
        }
        if !joined || open.is_empty() {
            break;
        }
    }
    let hole = hole.make_contiguous();

    let complete = triangulator.triangulate(hole.iter().map(|&(v, ..)| {
        let [x, _, z] = mesh.vertices[v as usize];
        [x, z]
    }));
    if !complete {
        ctx.warn("remove_vertex: triangulate() returned bad results");
    }

    merger.clear();
    let mut regions = Vec::new();
    let mut areas = Vec::new();
    for t in &triangulator.triangles {
        let [a, b, c] = t.map(|v| hole[v as usize]);
        merger.push_triangle([a.0, b.0, c.0], nvp);
        regions.push(if a.1 == b.1 && b.1 == c.1 { a.1 } else { MULTIPLE_REGS });
        areas.push(a.2);
    }
    merger.run(&mesh.vertices, nvp, |a, b| {
        if regions[a] != regions[b] {
            regions[a] = MULTIPLE_REGS;
        }
        regions.swap_remove(b);
        areas.swap_remove(b);
    });

    mesh.polys.extend_from_slice(&merger.polys);
    mesh.regions.append(&mut regions);
    mesh.areas.append(&mut areas);
}
