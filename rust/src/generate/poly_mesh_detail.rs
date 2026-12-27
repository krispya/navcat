use super::common::MULTIPLE_REGS;
use super::compact_heightfield::{CompactHeightfield, NOT_CONNECTED};
use super::context::BuildContext;
use super::planar::{next, prev};
use super::poly_mesh::PolyMesh;
use crate::geometry::{dist_to_poly, distance_pt_seg, poly_min_extent};
use crate::math::{EPSILON, Vec2, Vec3};

/// Set in the flags of a detail triangle for each edge on the boundary of the polygon, at bit 0, 2 and 4.
pub const DETAIL_EDGE_BOUNDARY: u8 = 0x1;

const UNSET_HEIGHT: u16 = 0xffff;
const MAX_VERTS: usize = 127;
const MAX_TRIS: usize = 255;
const MAX_VERTS_PER_EDGE: usize = 32;

/// The detail triangles of one polygon.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DetailMesh {
    pub vertices_base: u32,
    pub vertices_count: u32,
    pub triangles_base: u32,
    pub triangles_count: u32,
}

/// Triangle meshes with the height detail of each polygon of a [`PolyMesh`].
#[derive(Clone, Debug, Default)]
pub struct PolyMeshDetail {
    pub meshes: Vec<DetailMesh>,
    /// The vertices of each mesh, starting with those of the polygon.
    pub vertices: Vec<Vec3>,
    /// `[a, b, c, flags]`, with vertex indices relative to the mesh.
    pub triangles: Vec<[u8; 4]>,
}

/// The heights around one polygon.
#[derive(Default)]
struct HeightPatch {
    /// The heights of the cells, with one more cell on every side that is 0. Spreading to the cells next to a cell
    /// then doesn't have to check for the sides: a cell that has a height is left alone.
    data: Vec<u16>,
    x: i32,
    z: i32,
    width: i32,
    height: i32,
}

impl HeightPatch {
    /// How far the cells of a row are from those of the next one in `data`.
    #[inline(always)]
    fn stride(&self) -> usize {
        self.width as usize + 2
    }

    /// Unsets every height.
    fn reset(&mut self) {
        let stride = self.stride();
        let size = stride * (self.height as usize + 2);
        self.data.clear();
        self.data.resize(size, UNSET_HEIGHT);
        // the cells around the patch
        let last = size - stride;
        self.data[..stride].fill(0);
        self.data[last..].fill(0);
        for row in (stride..last).step_by(stride) {
            self.data[row] = 0;
            self.data[row + stride - 1] = 0;
        }
    }

    #[inline(always)]
    fn contains(&self, x: i32, z: i32) -> bool {
        x >= 0 && z >= 0 && x < self.width && z < self.height
    }

    /// How far the cells next to a cell are in `data`, in the order of [`super::common::DIR_OFFSETS`].
    #[inline(always)]
    fn offsets(&self) -> [isize; 4] {
        let stride = self.stride() as isize;
        [-1, stride, 1, -stride]
    }

    /// Where a cell of the patch is in `data`.
    #[inline(always)]
    fn index_of(&self, x: i32, z: i32) -> usize {
        (x + 1) as usize + (z + 1) as usize * self.stride()
    }

    /// The index of a cell, relative to the patch. `None` outside of the patch.
    #[inline(always)]
    fn index(&self, x: i32, z: i32) -> Option<usize> {
        self.contains(x, z).then(|| self.index_of(x, z))
    }

    /// The height at a position, or else the best one in the nearest ring of cells that has any.
    fn height_at(&self, p: Vec3, inverse_cell_size: f64, cell_height: f64, radius: i32) -> u16 {
        let cell = |v: f64, origin: i32, size: i32| {
            ((v * inverse_cell_size + 0.01).floor() as i32 - origin).min(size - 1).max(0)
        };
        let cx = cell(p[0], self.x, self.width);
        let cz = cell(p[2], self.z, self.height);
        let height = self.data[self.index_of(cx, cz)];
        if height != UNSET_HEIGHT {
            return height;
        }

        for ring in 1..=radius {
            let mut best = UNSET_HEIGHT;
            let mut best_distance = f64::MAX;
            for (x, z) in ring_cells(ring) {
                let Some(index) = self.index(cx + x, cz + z) else { continue };
                let height = self.data[index];
                if height != UNSET_HEIGHT {
                    let distance = (height as f64 * cell_height - p[1]).abs();
                    if distance < best_distance {
                        best = height;
                        best_distance = distance;
                    }
                }
            }
            if best != UNSET_HEIGHT {
                return best;
            }
        }
        UNSET_HEIGHT
    }
}

/// The cells of a square ring, starting next to the lower right corner and going up.
fn ring_cells(ring: i32) -> impl Iterator<Item = (i32, i32)> {
    let right = (1 - ring..=ring).map(move |z| (ring, z));
    let top = (-ring..ring).rev().map(move |x| (x, ring));
    let left = (-ring..ring).rev().map(move |z| (-ring, z));
    let bottom = (1 - ring..=ring).map(move |x| (x, -ring));
    right.chain(top).chain(left).chain(bottom)
}

/// Buffers that are reused for every polygon.
#[derive(Default)]
struct Scratch {
    patch: HeightPatch,
    /// The cells to spread heights from: where each is in the patch, and its span. This keeps its length, and what is
    /// in it from earlier polygons.
    queue: Vec<[u32; 2]>,
    /// the cells to continue from on the way to the center of a polygon, like `queue`
    stack: Vec<[u32; 2]>,
    verts: Vec<Vec3>,
    tris: Vec<[u8; 4]>,
    hull: Vec<u8>,
    samples: Vec<Vec3>,
    triangles: Vec<SampleTriangle>,
    delaunay: Delaunay,
}

/// Adds height detail to the polygons, so that their surface follows the heightfield.
///
/// Heights are sampled every `sample_distance` world units, and vertices are added until the surface is within
/// `sample_max_error` of the samples. With a distance of 0 the polygons are only triangulated.
pub fn build_poly_mesh_detail(
    ctx: &mut BuildContext,
    mesh: &PolyMesh,
    chf: &CompactHeightfield,
    sample_distance: f64,
    sample_max_error: f64,
) -> PolyMeshDetail {
    let count = mesh.poly_count();
    let mut detail = PolyMeshDetail {
        meshes: Vec::with_capacity(count),
        vertices: Vec::with_capacity(count * 6),
        triangles: Vec::with_capacity(count * 4),
    };

    let (cs, ch) = (mesh.cell_size, mesh.cell_height);
    let search_radius = (mesh.max_edge_error.ceil() as i32).max(1);
    let y_offset = mesh.bounds[1] + chf.cell_height;

    let mut scratch = Scratch::default();
    let mut outline: Vec<Vec3> = Vec::new();

    for i in 0..count {
        let poly = mesh.poly(i);

        let (mut min_x, mut max_x) = (chf.width as i32, 0);
        let (mut min_z, mut max_z) = (chf.height as i32, 0);
        outline.clear();
        for &v in poly {
            let [x, y, z] = mesh.vertices[v as usize];
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_z = min_z.min(z);
            max_z = max_z.max(z);
            outline.push([x as f64 * cs, y as f64 * ch, z as f64 * cs]);
        }

        let patch = &mut scratch.patch;
        patch.x = (min_x - 1).max(0);
        patch.z = (min_z - 1).max(0);
        patch.width = (max_x + 1).min(chf.width as i32) - patch.x;
        patch.height = (max_z + 1).min(chf.height as i32) - patch.z;
        let (queue, stack) = (&mut scratch.queue, &mut scratch.stack);
        fill_height_patch(ctx, chf, mesh, poly, mesh.regions[i], patch, queue, stack);

        build_poly_detail(ctx, &outline, sample_distance, sample_max_error, search_radius, chf, &mut scratch);

        detail.meshes.push(DetailMesh {
            vertices_base: detail.vertices.len() as u32,
            vertices_count: scratch.verts.len() as u32,
            triangles_base: detail.triangles.len() as u32,
            triangles_count: scratch.tris.len() as u32,
        });
        detail
            .vertices
            .extend(scratch.verts.iter().map(|v| [v[0] + mesh.bounds[0], v[1] + y_offset, v[2] + mesh.bounds[2]]));
        detail.triangles.extend_from_slice(&scratch.tris);
    }

    detail
}

/// Fills the patch with the heights of the region of the polygon, and extends them outwards to the rest of the patch.
fn fill_height_patch(
    ctx: &mut BuildContext,
    chf: &CompactHeightfield,
    mesh: &PolyMesh,
    poly: &[u32],
    region: u16,
    patch: &mut HeightPatch,
    queue: &mut Vec<[u32; 2]>,
    stack: &mut Vec<[u32; 2]>,
) {
    let border = mesh.border_size as i32;
    patch.reset();
    // Every cell gets into the queue once at most, and there is a place after the last one for cells that don't.
    let needed = (patch.width * patch.height) as usize + 1;
    if queue.len() < needed {
        queue.resize(needed, [0; 2]);
    }
    let mut count = 0;
    let mut empty = true;

    // Polygons made from several regions can't be sampled by region.
    if region != MULTIPLE_REGS {
        for z in 0..patch.height {
            let first = (patch.x + border) as usize + (patch.z + z + border) as usize * chf.width;
            let cells = &chf.cells[first..=first + patch.width as usize];
            let row_start = patch.index_of(0, z);
            let row = &mut patch.data[row_start..][..patch.width as usize];
            for (x, (cell, height)) in cells.windows(2).zip(row).enumerate() {
                for i in cell[0] as usize..cell[1] as usize {
                    if chf.regions[i] == region {
                        *height = chf.y[i];
                        empty = false;
                        // Continue from the spans next to another region. A span that isn't connected counts as one.
                        let [a, b, c, d] = chf.neighbours[i].map(|n| chf.regions[n as usize] != region);
                        if a || b || c || d {
                            queue[count] = [(row_start + x) as u32, i as u32];
                            count += 1;
                        }
                        break;
                    }
                }
            }
        }
    }

    if empty && let Some(seed) = seed_with_poly_center(ctx, chf, mesh, poly, patch, stack) {
        queue[0] = seed;
        count = 1;
    }

    // A cell next to one in the queue gets the height of the span next to that one's, when it has no height yet. The
    // cells around the patch have one.
    //
    // Which cells are new is hard to predict, so this does without a branch: it always writes a height and a place in
    // the queue. For a cell that isn't new, that is the height it has, and a place after the last one, which the next
    // cell replaces.
    let offsets = patch.offsets();
    let mut head = 0;
    while head < count {
        let [cell, i] = queue[head];
        head += 1;
        for (n, offset) in chf.neighbours[i as usize].into_iter().zip(offsets) {
            let index = (cell as isize + offset) as usize;
            let height = patch.data[index];
            let is_new = (height == UNSET_HEIGHT) & (n != NOT_CONNECTED);
            patch.data[index] = if is_new { chf.y[n as usize] } else { height };
            queue[count] = [index as u32, n];
            count += is_new as usize;
        }
    }
}

/// Fills in the height at the center of the polygon, by walking there from one of its vertices. Returns the cell and
/// the span to spread from, or `None` when there is no span near the polygon.
fn seed_with_poly_center(
    ctx: &mut BuildContext,
    chf: &CompactHeightfield,
    mesh: &PolyMesh,
    poly: &[u32],
    patch: &mut HeightPatch,
    stack: &mut Vec<[u32; 2]>,
) -> Option<[u32; 2]> {
    const OFFSETS: [[i32; 2]; 9] = [[0, 0], [-1, -1], [0, -1], [1, -1], [1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0]];
    let border = mesh.border_size as i32;

    // Find the span closest to a vertex.
    let mut start = None;
    let mut best = UNSET_HEIGHT as i32;
    'search: for &v in poly {
        let [vx, vy, vz] = mesh.vertices[v as usize];
        for [dx, dz] in OFFSETS {
            let (x, z) = (vx + dx, vz + dz);
            let Some(index) = patch.index(x - patch.x, z - patch.z) else { continue };
            for i in chf.cell((x + border) as usize, (z + border) as usize) {
                let distance = (vy - chf.y[i] as i32).abs();
                if distance < best {
                    best = distance;
                    start = Some([index as u32, i as u32]);
                    if distance == 0 {
                        break 'search;
                    }
                }
            }
        }
    }
    let Some(start) = start else {
        ctx.warn("build_poly_mesh_detail: no walkable space near polygon");
        return None;
    };

    let mut center = [0, 0];
    for &v in poly {
        center[0] += mesh.vertices[v as usize][0];
        center[1] += mesh.vertices[v as usize][2];
    }
    let [center_x, center_z] = center.map(|sum| sum.div_euclid(poly.len() as i32));
    let (center_x, center_z) = (center_x - patch.x, center_z - patch.z);
    let center = patch.index(center_x, center_z);

    // Depth first, because simplified outlines can block the direct way. Heights that are still unset mark the cells
    // that weren't visited.
    let stride = patch.stride();
    let offsets = patch.offsets();
    stack.clear();
    stack.push(start);
    let mut current = start;
    loop {
        let Some(top) = stack.pop() else {
            ctx.warn("Walk towards polygon center failed to reach center");
            break;
        };
        current = top;
        let [cell, i] = current;
        if Some(cell as usize) == center {
            break;
        }

        // Push the direction towards the center last, to try it first.
        let x = (cell as usize % stride) as i32 - 1;
        let z = (cell as usize / stride) as i32 - 1;
        let direct = if x == center_x {
            if center_z > z { 1 } else { 3 }
        } else if center_x > x {
            2
        } else {
            0
        };
        let mut dirs = [0, 1, 2, 3];
        dirs.swap(direct, 3);

        for dir in dirs {
            let n = chf.neighbours[i as usize][dir];
            let index = (cell as isize + offsets[dir]) as usize;
            if n != NOT_CONNECTED && patch.data[index] == UNSET_HEIGHT {
                patch.data[index] = 0;
                stack.push([index as u32, n]);
            }
        }
    }

    patch.reset();
    patch.data[current[0] as usize] = chf.y[current[1] as usize];
    Some(current)
}

/// Spreads the samples a bit, so that they aren't exactly on a grid. That would make the triangulation ambiguous.
fn jitter(i: usize) -> [f64; 2] {
    let spread = |factor: u32| (((i as u32).wrapping_mul(factor) & 0xffff) as f64 / 65535.0) * 2.0 - 1.0;
    [spread(0x8da6_b343), spread(0xd816_3841)]
}

fn build_poly_detail(
    ctx: &mut BuildContext,
    outline: &[Vec3],
    sample_distance: f64,
    sample_max_error: f64,
    search_radius: i32,
    chf: &CompactHeightfield,
    scratch: &mut Scratch,
) {
    let Scratch { patch, verts, tris, hull, samples, triangles, delaunay, .. } = scratch;
    let cs = chf.cell_size;
    let ch = chf.cell_height;
    let ics = 1.0 / cs;
    let len = outline.len();

    verts.clear();
    verts.extend_from_slice(outline);
    hull.clear();

    // Tessellate the outline. This only depends on the edge, so that there are no gaps between polygons.
    let mut edge = [[0.0; 3]; MAX_VERTS_PER_EDGE + 1];
    let mut kept: Vec<usize> = Vec::with_capacity(MAX_VERTS_PER_EDGE);
    for i in 0..len {
        let j = prev(i, len);
        hull.push(j as u8);
        if sample_distance <= 0.0 {
            continue;
        }

        let (mut a, mut b) = (outline[j], outline[i]);
        let swapped = if (a[0] - b[0]).abs() < 1e-6 { a[2] > b[2] } else { a[0] > b[0] };
        if swapped {
            std::mem::swap(&mut a, &mut b);
        }

        let (dx, dy, dz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let mut count = ((dx * dx + dz * dz).sqrt() / sample_distance).floor() as usize;
        count = count.saturating_add(1).min(MAX_VERTS_PER_EDGE - 1);
        if verts.len() + count >= MAX_VERTS {
            count = (MAX_VERTS - 1).saturating_sub(verts.len());
        }
        if count < 2 {
            continue;
        }

        for (k, sample) in edge[..=count].iter_mut().enumerate() {
            let u = k as f64 / count as f64;
            let p = [a[0] + dx * u, a[1] + dy * u, a[2] + dz * u];
            *sample = [p[0], patch.height_at(p, ics, ch, search_radius) as f64 * ch, p[2]];
        }

        // Keep the samples that are too far from the simplified edge.
        kept.clear();
        kept.extend([0, count]);
        let mut k = 0;
        while k < kept.len() - 1 {
            let (start, end) = (kept[k], kept[k + 1]);
            let mut max_deviation = 0.0;
            let mut furthest = None;
            for m in start + 1..end {
                let deviation = distance_pt_seg(edge[m], edge[start], edge[end]);
                if deviation > max_deviation {
                    max_deviation = deviation;
                    furthest = Some(m);
                }
            }
            match furthest {
                Some(m) if max_deviation > sample_max_error * sample_max_error => kept.insert(k + 1, m),
                _ => k += 1,
            }
        }

        let mut add = |k: usize| {
            hull.push(verts.len() as u8);
            verts.push(edge[k]);
        };
        let inner = &kept[1..kept.len() - 1];
        if swapped {
            inner.iter().rev().for_each(|&k| add(k));
        } else {
            inner.iter().for_each(|&k| add(k));
        }
    }

    tris.clear();
    triangulate_hull(verts, hull, len, tris);

    // Don't add samples inside of slivers and small polygons.
    if sample_distance > 0.0 && poly_min_extent(outline) >= sample_distance * 2.0 {
        let mut min = outline[0];
        let mut max = outline[0];
        for &v in &outline[1..] {
            min = crate::math::min3(min, v);
            max = crate::math::max3(max, v);
        }

        let to_grid = |v: f64| v / sample_distance;
        let (x0, x1) = (to_grid(min[0]).floor() as i32, to_grid(max[0]).ceil() as i32);
        let (z0, z1) = (to_grid(min[2]).floor() as i32, to_grid(max[2]).ceil() as i32);
        samples.clear();
        for z in z0..z1 {
            for x in x0..x1 {
                let p = [x as f64 * sample_distance, (max[1] + min[1]) * 0.5, z as f64 * sample_distance];
                // Skip samples outside of the polygon, or close to its edges.
                if dist_to_poly(outline, p) > -sample_distance / 2.0 {
                    continue;
                }
                let height = patch.height_at(p, ics, ch, search_radius);
                let [jx, jz] = jitter(samples.len());
                samples.push([p[0] + jx * cs * 0.1, height as f64 * ch, p[2] + jz * cs * 0.1]);
            }
        }

        // Add the sample with the largest error, until all of them are close enough.
        while verts.len() < MAX_VERTS {
            triangles.clear();
            triangles.extend(tris.iter().map(|t| SampleTriangle::new(verts, t)));

            let mut max_error = 0.0;
            let mut worst = None;
            for (i, &sample) in samples.iter().enumerate() {
                // Samples outside of the mesh have no error.
                if let Some(error) = height_error(triangles, sample)
                    && error > max_error
                {
                    max_error = error;
                    worst = Some(i);
                }
            }
            let Some(worst) = worst else { break };
            if max_error <= sample_max_error {
                break;
            }

            verts.push(samples[worst]);
            samples[worst] = [f64::NAN; 3];
            delaunay.triangulate(ctx, verts, hull, tris);
        }

        if tris.len() > MAX_TRIS {
            ctx.warn(format!("build_poly_mesh_detail: Shrinking triangle count from {} to max {MAX_TRIS}", tris.len()));
            tris.truncate(MAX_TRIS);
        }
    }

    set_boundary_flags(tris, hull);
}

/// A triangle with the parts of the height interpolation that don't depend on the sample.
struct SampleTriangle {
    a: Vec3,
    ac: Vec3,
    ab: Vec3,
    dot00: f64,
    dot01: f64,
    dot11: f64,
    inverse_denominator: f64,
}

impl SampleTriangle {
    #[inline(always)]
    fn new(verts: &[Vec3], t: &[u8; 4]) -> Self {
        let a = verts[t[0] as usize];
        let ac = crate::math::sub(verts[t[2] as usize], a);
        let ab = crate::math::sub(verts[t[1] as usize], a);
        let dot00 = ac[0] * ac[0] + ac[2] * ac[2];
        let dot01 = ac[0] * ab[0] + ac[2] * ab[2];
        let dot11 = ab[0] * ab[0] + ab[2] * ab[2];
        Self { a, ac, ab, dot00, dot01, dot11, inverse_denominator: 1.0 / (dot00 * dot11 - dot01 * dot01) }
    }
}

/// How far the sample is above or below the mesh. When several triangles contain the sample, the smallest error counts.
#[inline]
fn height_error(triangles: &[SampleTriangle], p: Vec3) -> Option<f64> {
    const EPS: f64 = 1e-4;
    let mut min = f64::MAX;
    for t in triangles {
        let (x, z) = (p[0] - t.a[0], p[2] - t.a[2]);
        let dot02 = t.ac[0] * x + t.ac[2] * z;
        let dot12 = t.ab[0] * x + t.ab[2] * z;
        let u = (t.dot11 * dot02 - t.dot01 * dot12) * t.inverse_denominator;
        let v = (t.dot00 * dot12 - t.dot01 * dot02) * t.inverse_denominator;
        if u >= -EPS && v >= -EPS && u + v <= 1.0 + EPS {
            let y = t.a[1] + t.ac[1] * u + t.ab[1] * v;
            min = min.min((y - p[1]).abs());
        }
    }
    (min != f64::MAX).then_some(min)
}

#[inline(always)]
fn distance_xz(a: Vec3, b: Vec3) -> f64 {
    let (dx, dz) = (b[0] - a[0], b[2] - a[2]);
    (dx * dx + dz * dz).sqrt()
}

/// Triangulates the outline of a convex polygon. Vertices from `polygon_len` on were added along its edges.
fn triangulate_hull(verts: &[Vec3], hull: &[u8], polygon_len: usize, tris: &mut Vec<[u8; 4]>) {
    let len = hull.len();
    let vert = |i: usize| verts[hull[i] as usize];

    // Start with the corner of the polygon that makes the smallest triangle.
    let (mut start, mut left, mut right) = (0, 1, len - 1);
    let mut min_perimeter = f64::MAX;
    for (i, &vertex) in hull.iter().enumerate() {
        if vertex as usize >= polygon_len {
            continue;
        }
        let (p, n) = (prev(i, len), next(i, len));
        let perimeter = distance_xz(vert(p), vert(i)) + distance_xz(vert(i), vert(n)) + distance_xz(vert(n), vert(p));
        if perimeter < min_perimeter {
            (start, left, right) = (i, n, p);
            min_perimeter = perimeter;
        }
    }
    tris.push([hull[start], hull[left], hull[right], 0]);

    // Then advance along both sides, taking the shorter step.
    while next(left, len) != right {
        let next_left = next(left, len);
        let next_right = prev(right, len);
        let left_length = distance_xz(vert(left), vert(next_left)) + distance_xz(vert(next_left), vert(right));
        let right_length = distance_xz(vert(right), vert(next_right)) + distance_xz(vert(left), vert(next_right));
        if left_length < right_length {
            tris.push([hull[left], hull[next_left], hull[right], 0]);
            left = next_left;
        } else {
            tris.push([hull[left], hull[next_right], hull[right], 0]);
            right = next_right;
        }
    }
}

/// Marks the triangle edges that lie on the outline.
fn set_boundary_flags(tris: &mut [[u8; 4]], hull: &[u8]) {
    let mut after = [u8::MAX; 256];
    for (i, &v) in hull.iter().enumerate() {
        after[v as usize] = hull[next(i, hull.len())];
    }
    for t in tris {
        let [a, b, c, _] = *t;
        let flag = |from: u8, to: u8| if after[from as usize] == to { DETAIL_EDGE_BOUNDARY } else { 0 };
        t[3] = flag(a, b) | flag(b, c) << 2 | flag(c, a) << 4;
    }
}

/// No face was found on this side of the edge yet.
const UNDEFINED: i32 = -1;
/// The edge is on the outline.
const HULL: i32 = -2;

#[derive(Clone, Copy)]
struct Edge {
    s: u8,
    t: u8,
    left: i32,
    right: i32,
}

/// Delaunay triangulation that keeps the edges of the outline.
#[derive(Default)]
struct Delaunay {
    edges: Vec<Edge>,
    faces: i32,
}

impl Delaunay {
    fn triangulate(&mut self, ctx: &mut BuildContext, points: &[Vec3], hull: &[u8], tris: &mut Vec<[u8; 4]>) {
        self.edges.clear();
        self.faces = 0;
        for (i, &t) in hull.iter().enumerate() {
            self.add_edge(ctx, points, hull[prev(i, hull.len())], t, HULL, UNDEFINED);
        }

        let mut i = 0;
        while i < self.edges.len() {
            if self.edges[i].left == UNDEFINED {
                self.complete_facet(ctx, points, i);
            }
            if self.edges[i].right == UNDEFINED {
                self.complete_facet(ctx, points, i);
            }
            i += 1;
        }

        // Collect the triangles from the edges of each face.
        const NONE: u8 = u8::MAX;
        tris.clear();
        tris.resize(self.faces as usize, [NONE; 4]);
        for edge in &self.edges {
            for (face, s, t) in [(edge.right, edge.s, edge.t), (edge.left, edge.t, edge.s)] {
                if face < 0 {
                    continue;
                }
                let tri = &mut tris[face as usize];
                if tri[0] == NONE {
                    tri[0] = s;
                    tri[1] = t;
                } else if tri[0] == t {
                    tri[2] = s;
                } else if tri[1] == s {
                    tri[2] = t;
                }
            }
        }

        let mut i = 0;
        while i < tris.len() {
            if tris[i][..3].contains(&NONE) {
                ctx.warn(format!("delaunay: Removing dangling face {i} {:?}", &tris[i][..3]));
                tris.swap_remove(i);
            } else {
                i += 1;
            }
        }
    }

    fn find_edge(&self, s: u8, t: u8) -> Option<usize> {
        self.edges.iter().position(|e| (e.s == s && e.t == t) || (e.s == t && e.t == s))
    }

    fn add_edge(&mut self, ctx: &mut BuildContext, points: &[Vec3], s: u8, t: u8, left: i32, right: i32) {
        if self.edges.len() >= points.len() * 10 {
            ctx.error(format!("delaunay: Too many edges ({})", self.edges.len()));
        } else if self.find_edge(s, t).is_none() {
            self.edges.push(Edge { s, t, left, right });
        }
    }

    /// Sets the face to the left of the edge from `s` to `t`, unless it already has one.
    fn set_left_face(&mut self, edge: usize, s: u8, t: u8, face: i32) {
        let edge = &mut self.edges[edge];
        if edge.s == s && edge.t == t && edge.left == UNDEFINED {
            edge.left = face;
        } else if edge.t == s && edge.s == t && edge.right == UNDEFINED {
            edge.right = face;
        }
    }

    fn set_or_add_left_face(&mut self, ctx: &mut BuildContext, points: &[Vec3], s: u8, t: u8, face: i32) {
        match self.find_edge(s, t) {
            Some(edge) => self.set_left_face(edge, s, t, face),
            None => self.add_edge(ctx, points, s, t, face, UNDEFINED),
        }
    }

    /// Finds the triangle on an open side of the edge.
    fn complete_facet(&mut self, ctx: &mut BuildContext, points: &[Vec3], edge: usize) {
        const EPS: f64 = 1e-5;
        const TOLERANCE: f64 = 0.001;

        let (s, t) = match self.edges[edge] {
            Edge { s, t, left: UNDEFINED, .. } => (s, t),
            Edge { s, t, right: UNDEFINED, .. } => (t, s),
            _ => return,
        };
        let point = |i: u8| -> Vec2 { [points[i as usize][0], points[i as usize][2]] };
        let (ps, pt) = (point(s), point(t));
        let (stx, stz) = (pt[0] - ps[0], pt[1] - ps[1]);

        // The best point is the one whose circle through s and t contains no other point.
        let mut best: Option<(u8, Vec2, f64)> = None;
        for u in 0..points.len() as u8 {
            if u == s || u == t {
                continue;
            }
            let pu = point(u);
            if stx * (pu[1] - ps[1]) - stz * (pu[0] - ps[0]) <= EPS {
                continue;
            }
            if let Some((_, center, radius)) = best {
                let (dx, dz) = (pu[0] - center[0], pu[1] - center[1]);
                let distance = (dx * dx + dz * dz).sqrt();
                if distance > radius * (1.0 + TOLERANCE) {
                    continue;
                }
                // Points on the circle are ambiguous. Make sure that the new edges don't cross others.
                if distance >= radius * (1.0 - TOLERANCE)
                    && (self.overlaps_edges(points, s, u) || self.overlaps_edges(points, t, u))
                {
                    continue;
                }
            }
            let (center, radius) = circumcircle(ps, pt, pu);
            best = Some((u, center, radius));
        }

        if let Some((u, ..)) = best {
            let face = self.faces;
            self.set_left_face(edge, s, t, face);
            self.set_or_add_left_face(ctx, points, u, s, face);
            self.set_or_add_left_face(ctx, points, t, u, face);
            self.faces += 1;
        } else {
            self.set_left_face(edge, s, t, HULL);
        }
    }

    fn overlaps_edges(&self, points: &[Vec3], s: u8, t: u8) -> bool {
        self.edges.iter().any(|edge| {
            // Edges that share a point don't overlap.
            if edge.s == s || edge.s == t || edge.t == s || edge.t == t {
                return false;
            }
            let point = |i: u8| -> Vec2 { [points[i as usize][0], points[i as usize][2]] };
            segments_cross(point(edge.s), point(edge.t), point(s), point(t))
        })
    }
}

fn segments_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let sub = |p: Vec2, q: Vec2| [p[0] - q[0], p[1] - q[1]];
    let cross = |p: Vec2, q: Vec2| p[0] * q[1] - p[1] * q[0];
    let ab = sub(b, a);
    let a1 = cross(ab, sub(d, a));
    let a2 = cross(ab, sub(c, a));
    if a1 * a2 < 0.0 {
        let a3 = cross(sub(d, c), sub(a, c));
        let a4 = a3 + a2 - a1;
        return a3 * a4 < 0.0;
    }
    false
}

fn circumcircle(a: Vec2, b: Vec2, c: Vec2) -> (Vec2, f64) {
    let (bx, bz) = (b[0] - a[0], b[1] - a[1]);
    let (cx, cz) = (c[0] - a[0], c[1] - a[1]);
    let cross = bx * cz - bz * cx;
    if cross.abs() <= EPSILON {
        return (a, 0.0);
    }
    let b_sqr = bx * bx + bz * bz;
    let c_sqr = cx * cx + cz * cz;
    let d = 0.5 / cross;
    let ux = (cz * b_sqr - bz * c_sqr) * d;
    let uz = (bx * c_sqr - cx * b_sqr) * d;
    ([ux + a[0], uz + a[1]], (ux * ux + uz * uz).sqrt())
}
