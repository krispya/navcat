use std::ops::Range;

use super::common::{AREA_BORDER, BORDER_REG, BORDER_VERTEX, CONTOUR_REG_MASK};
use super::compact_heightfield::CompactHeightfield;
use super::context::BuildContext;
use super::planar::{Point, intersects, is_left, is_left_or_on, next, prev};
use super::workspace::dirty;
use crate::math::Box3;

const MAX_WALK_ITERATIONS: usize = 40000;

/// `[x, y, z, connection]` in voxels. The connection holds the region across the edge that starts at this vertex,
/// and the [`BORDER_VERTEX`] and [`AREA_BORDER`] flags.
pub type ContourVertex = [i32; 4];

#[derive(Clone, Debug, Default)]
pub struct Contour {
    /// Simplified outline. Empty for holes that were merged into the outline of their region.
    pub vertices: Vec<ContourVertex>,
    pub raw_vertices: Vec<ContourVertex>,
    pub region: u16,
    pub area: u8,
}

#[derive(Clone, Debug)]
pub struct ContourSet {
    pub contours: Vec<Contour>,
    pub bounds: Box3,
    pub cell_size: f64,
    pub cell_height: f64,
    pub width: usize,
    pub height: usize,
    pub border_size: usize,
    pub max_error: f64,
}

/// Which edges are split when they are longer than the maximum edge length.
#[derive(Clone, Copy, Debug)]
pub struct ContourTessellation {
    pub wall_edges: bool,
    pub area_edges: bool,
}

impl Default for ContourTessellation {
    fn default() -> Self {
        Self { wall_edges: true, area_edges: false }
    }
}

/// Traces the outlines of the regions.
///
/// `max_simplification_error` is how far a simplified edge may be from the raw one, and `max_edge_length` splits
/// longer edges unless it is 0. Both are in voxels.
pub fn build_contours(
    ctx: &mut BuildContext,
    chf: &mut CompactHeightfield,
    max_simplification_error: f64,
    max_edge_length: f64,
    tessellation: ContourTessellation,
) -> ContourSet {
    // The edges between regions are marked in the memory of the heightfield.
    let mut edges = std::mem::take(&mut chf.workspace.edges);
    let marked = dirty(&mut edges, chf.span_count());
    let contours = trace_contours(ctx, chf, marked, max_simplification_error, max_edge_length, tessellation);
    chf.workspace.edges = edges;
    contours
}

fn trace_contours(
    ctx: &mut BuildContext,
    chf: &CompactHeightfield,
    edges: &mut [u8],
    max_simplification_error: f64,
    max_edge_length: f64,
    tessellation: ContourTessellation,
) -> ContourSet {
    let border_size = chf.border_size;
    let mut bounds = chf.bounds;
    if border_size > 0 {
        let pad = border_size as f64 * chf.cell_size;
        bounds[0] += pad;
        bounds[2] += pad;
        bounds[3] -= pad;
        bounds[5] -= pad;
    }

    mark_edges(&chf.regions, &chf.neighbours, edges);

    let mut contours = Vec::new();
    let mut raw = Vec::new();
    let mut simplified = Vec::new();
    let mut simplifier = Simplifier::default();

    for z in 0..chf.height {
        let row = &chf.cells[z * chf.width..=(z + 1) * chf.width];
        let row_end = row[chf.width] as usize;
        let mut x = 0;
        // Tracing a contour clears its edges.
        let mut i = find_edge(edges, row[0] as usize, row_end);
        while i < row_end {
            while row[x + 1] as usize <= i {
                x += 1;
            }
            raw.clear();
            simplified.clear();
            walk_contour(ctx, x as i32, z as i32, i, chf, edges, &mut raw);
            simplifier.simplify(&raw, &mut simplified, max_simplification_error, max_edge_length, tessellation);
            remove_degenerate_segments(&mut simplified);

            if simplified.len() >= 3 {
                let offset = border_size as i32;
                let without_border = |vertices: &[ContourVertex]| {
                    vertices.iter().map(|&[x, y, z, r]| [x - offset, y, z - offset, r]).collect()
                };
                contours.push(Contour {
                    vertices: without_border(&simplified),
                    raw_vertices: without_border(&raw),
                    region: chf.regions[i],
                    area: chf.areas[i],
                });
            }
            i = find_edge(edges, i + 1, row_end);
        }
    }

    merge_holes(ctx, &mut contours, chf.max_regions as usize + 1);

    ContourSet {
        contours,
        bounds,
        cell_size: chf.cell_size,
        cell_height: chf.cell_height,
        width: chf.width - border_size * 2,
        height: chf.height - border_size * 2,
        border_size,
        max_error: max_simplification_error,
    }
}

/// Marks the edges between regions, with a bit per direction. Spans that are a region of their own get none.
fn mark_edges(regions: &[u16], neighbours: &[[u32; 4]], edges: &mut [u8]) {
    for ((edge, &region), span) in edges.iter_mut().zip(regions).zip(neighbours).skip(1) {
        let mut mask = 0;
        for (dir, &n) in span.iter().enumerate() {
            mask |= u8::from(regions[n as usize] != region) << dir;
        }
        // Written for every span, because most spans have a region and few have edges.
        let keep = (region != 0) & (region & BORDER_REG == 0) & (mask != 0xf);
        *edge = if keep { mask } else { 0 };
    }
}

/// The first span from `start` with a marked edge, or `end`.
fn find_edge(edges: &[u8], start: usize, end: usize) -> usize {
    edges[start.min(end)..end].iter().position(|&edge| edge != 0).map_or(end, |offset| start + offset)
}

/// Whether the corner between four spans is on the border of the tile between two regions, in which case it is removed
/// later: two border spans of the same region in a row, followed by two of the same area inside the tile.
#[inline]
fn is_border_vertex(chf: &CompactHeightfield, spans: [usize; 4]) -> bool {
    let regions = spans.map(|i| chf.regions[i]);
    if regions.iter().fold(0, |all, region| all | region) & BORDER_REG == 0 {
        return false;
    }
    // Region and area, so that vertices between two areas are kept.
    let codes = spans.map(|i| chf.regions[i] as u32 | (chf.areas[i] as u32) << 16);
    let border = BORDER_REG as u32;
    codes.iter().all(|&c| c != 0)
        && (0..4).any(|j| {
            let [a, b, c, d] = [codes[j], codes[(j + 1) & 3], codes[(j + 2) & 3], codes[(j + 3) & 3]];
            a & border != 0 && a == b && (c | d) & border == 0 && c >> 16 == d >> 16
        })
}

/// Finds out whether a walk goes around in circles, by comparing with an earlier step (Brent's algorithm).
pub(super) struct CycleDetector {
    earlier: (usize, usize),
    steps: u32,
    limit: u32,
}

impl CycleDetector {
    #[inline(always)]
    pub fn new() -> Self {
        Self { earlier: (usize::MAX, 0), steps: 0, limit: 8 }
    }

    #[inline(always)]
    pub fn is_repeated(&mut self, i: usize, dir: usize) -> bool {
        if self.earlier == (i, dir) {
            return true;
        }
        self.steps += 1;
        if self.steps == self.limit {
            *self = Self { earlier: (i, dir), steps: 0, limit: self.limit * 2 };
        }
        false
    }
}

/// Follows the marked edges around the contour that starts at span `start`, and clears them.
fn walk_contour(
    ctx: &mut BuildContext,
    mut x: i32,
    mut z: i32,
    start: usize,
    chf: &CompactHeightfield,
    edges: &mut [u8],
    points: &mut Vec<ContourVertex>,
) {
    let start_dir = edges[start].trailing_zeros() as usize;
    let area = chf.areas[start];
    let mut i = start;
    let mut dir = start_dir;
    let mut cycle = CycleDetector::new();

    for _ in 1..MAX_WALK_ITERATIONS {
        let n = chf.neighbours[i][dir] as usize;
        if edges[i] & (1 << dir) != 0 {
            // The spans around the corner at the end of the edge: this one, and going around clockwise.
            let next_dir = (dir + 1) & 3;
            let c = chf.neighbours[i][next_dir] as usize;
            let d = chf.neighbours[c][dir] as usize;
            let e = chf.neighbours[n][next_dir] as usize;
            let opposite = if d != 0 { d } else { e };
            // A missing neighbour has height 0.
            let y = chf.y[i].max(chf.y[n]).max(chf.y[c]).max(chf.y[e]).max(chf.y[d]) as i32;
            let (px, pz) = match dir {
                0 => (x, z + 1),
                1 => (x + 1, z + 1),
                2 => (x + 1, z),
                _ => (x, z),
            };
            let mut connection = chf.regions[n] as u32;
            if n != 0 && chf.areas[n] != area {
                connection |= AREA_BORDER;
            }
            if is_border_vertex(chf, [i, n, opposite, c]) {
                connection |= BORDER_VERTEX;
            }
            points.push([px, y, pz, connection as i32]);

            edges[i] &= !(1 << dir);
            dir = (dir + 1) & 3; // rotate clockwise
            cycle = CycleDetector::new();
        } else {
            if n == 0 {
                ctx.warn(format!("walk_contour: encountered unexpected disconnected neighbour at ({x}, {z})"));
                return;
            }
            let [dx, dz] = super::common::DIR_OFFSETS[dir];
            x += dx;
            z += dz;
            i = n;
            dir = (dir + 3) & 3; // rotate counter-clockwise
        }
        // Where floors overlap, spans can be connected in only one direction, and the walk can miss the start. Without
        // edges to clear it goes around in circles from there on.
        if i == start && dir == start_dir || cycle.is_repeated(i, dir) {
            break;
        }
    }
}

#[inline(always)]
fn distance_pt_seg_sqr(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (abx, abz) = (b[0] - a[0], b[1] - a[1]);
    let d = abx * abx + abz * abz;
    let mut t = abx * (p[0] - a[0]) + abz * (p[1] - a[1]);
    if d > 0.0 {
        t /= d;
    }
    t = t.clamp(0.0, 1.0);
    let (dx, dz) = (a[0] + t * abx - p[0], a[1] + t * abz - p[1]);
    dx * dx + dz * dz
}

/// The point furthest from a line segment.
struct Furthest {
    distance: f64,
    index: Option<usize>,
}

impl Furthest {
    /// Looks at the points in `range`, from first to last or the other way around. The first of equal points wins.
    fn search<const FORWARD: bool>(&mut self, points: &[[f64; 2]], range: Range<usize>, (a, b): ([f64; 2], [f64; 2])) {
        const BLOCK: usize = 8;
        let first = range.start;
        let points = &points[range];
        let mut search_block = |start: usize| {
            // Calculating several distances before comparing them lets the compiler use SIMD.
            let block = &points[start..points.len().min(start + BLOCK)];
            let mut distances = [0.0; BLOCK];
            if let Ok(block) = <&[[f64; 2]; BLOCK]>::try_from(block) {
                for i in 0..BLOCK {
                    distances[i] = distance_pt_seg_sqr(block[i], a, b);
                }
            } else {
                for (distance, &p) in distances.iter_mut().zip(block) {
                    *distance = distance_pt_seg_sqr(p, a, b);
                }
            }
            let mut compare = |i: usize| {
                if distances[i] > self.distance {
                    *self = Self { distance: distances[i], index: Some(first + start + i) };
                }
            };
            if FORWARD { (0..BLOCK).for_each(&mut compare) } else { (0..BLOCK).rev().for_each(&mut compare) }
        };
        let starts = (0..points.len()).step_by(BLOCK);
        if FORWARD { starts.for_each(&mut search_block) } else { starts.rev().for_each(&mut search_block) }
    }
}

/// What simplifying a contour works with, kept for the next contour.
#[derive(Default)]
struct Simplifier {
    /// the raw vertices that are kept, in order
    outline: Vec<u32>,
    /// the vertices of the outline that come after the edge that is being looked at, the next one last
    pending: Vec<u32>,
    /// where the raw vertices are on the xz plane
    coordinates: Vec<[f64; 2]>,
}

impl Simplifier {
    /// Finds the vertices that are needed for an outline close enough to the raw one.
    fn simplify(
        &mut self,
        points: &[ContourVertex],
        simplified: &mut Vec<ContourVertex>,
        max_error: f64,
        max_edge_length: f64,
        tessellation: ContourTessellation,
    ) {
        let Self { outline, pending, coordinates } = self;
        let len = points.len();
        let at = |i: usize| (points[i][0], points[i][2]);
        let region = |i: usize| points[i][3] as u32 & CONTOUR_REG_MASK;
        let is_area_border = |i: usize| points[i][3] as u32 & AREA_BORDER != 0;
        let wrap = |i: usize| if i >= len { i - len } else { i };

        outline.clear();
        if (0..len).any(|i| region(i) != 0) {
            // Keep the points where the neighbouring region changes.
            for i in 0..len {
                let n = wrap(i + 1);
                if region(i) != region(n) || is_area_border(i) != is_area_border(n) {
                    outline.push(i as u32);
                }
            }
        }

        if outline.is_empty() {
            // There are no neighbours, start with the lower left and upper right corners.
            let mut lower = 0;
            let mut upper = 0;
            for i in 0..len {
                if at(i) < at(lower) {
                    lower = i;
                }
                if at(i) > at(upper) {
                    upper = i;
                }
            }
            outline.push(lower as u32);
            outline.push(upper as u32);
        }

        // Add points until every raw point is close enough to the simplified outline.
        let max_error_sqr = max_error * max_error;
        coordinates.clear();
        coordinates.extend(points.iter().map(|p| [p[0] as f64, p[2] as f64]));
        let coordinates = &coordinates[..];
        refine(outline, pending, |ai, bi| {
            // Walk the segment in lexicographic order, so that the result is the same for the contour on the other side.
            let forward = at(bi) > at(ai);
            let first = if forward { wrap(ai + 1) } else { wrap(bi + len - 1) };
            // Only simplify edges next to walls or between areas.
            if region(first) != 0 && !is_area_border(first) {
                return None;
            }

            let mut furthest = Furthest { distance: 0.0, index: None };
            let (from, to) = if forward { (ai, bi) } else { (bi, ai) };
            let segment = (coordinates[from], coordinates[to]);
            // The points between the two, which can go past the last point.
            let (until_end, from_start) = if ai < bi { (ai + 1..bi, 0..0) } else { (ai + 1..len, 0..bi) };
            if forward {
                furthest.search::<true>(coordinates, until_end, segment);
                furthest.search::<true>(coordinates, from_start, segment);
            } else {
                furthest.search::<false>(coordinates, from_start, segment);
                furthest.search::<false>(coordinates, until_end, segment);
            }
            furthest.index.filter(|_| furthest.distance > max_error_sqr)
        });

        // Split long edges.
        if max_edge_length > 0.0 && (tessellation.wall_edges || tessellation.area_edges) {
            refine(outline, pending, |ai, bi| {
                let c = wrap(ai + 1);
                if !(tessellation.wall_edges && region(c) == 0) && !(tessellation.area_edges && is_area_border(c)) {
                    return None;
                }
                let (a, b) = (at(ai), at(bi));
                let (dx, dz) = ((b.0 - a.0) as f64, (b.1 - a.1) as f64);
                let count = if bi < ai { bi + len - ai } else { bi - ai };
                if dx * dx + dz * dz <= max_edge_length * max_edge_length || count <= 1 {
                    return None;
                }
                // Round in lexicographic order, so that the contour on the other side gets the same point.
                let half = if b > a { count / 2 } else { count.div_ceil(2) };
                Some((ai + half) % len)
            });
        }

        // The border flag comes from the raw point itself, and the neighbour from the one after it.
        simplified.clear();
        simplified.extend(outline.iter().map(|&i| {
            let i = i as usize;
            let connection = points[wrap(i + 1)][3] as u32 & (CONTOUR_REG_MASK | AREA_BORDER);
            [points[i][0], points[i][1], points[i][2], (connection | points[i][3] as u32 & BORDER_VERTEX) as i32]
        }));
    }
}

/// Splits the edges of an outline at the vertex that `split` returns for the two ends of an edge, until it returns
/// none for every edge.
///
/// The vertices that are still to come wait on a stack, so that a split doesn't move the rest of the outline.
fn refine(outline: &mut Vec<u32>, pending: &mut Vec<u32>, mut split: impl FnMut(usize, usize) -> Option<usize>) {
    let Some(&first) = outline.first() else { return };
    pending.clear();
    pending.push(first);
    pending.extend(outline[1..].iter().rev());
    outline.truncate(1);
    let mut a = first;
    // The last edge goes back to the first vertex, which is at the bottom of the stack.
    while let Some(&b) = pending.last() {
        if let Some(middle) = split(a as usize, b as usize) {
            pending.push(middle as u32);
            continue;
        }
        pending.pop();
        if pending.is_empty() {
            break;
        }
        outline.push(b);
        a = b;
    }
}

/// Removes vertices at the same place as the next one, which would confuse the triangulation.
fn remove_degenerate_segments(simplified: &mut Vec<ContourVertex>) {
    for i in (0..simplified.len()).rev() {
        let (a, b) = (simplified[i], simplified[next(i, simplified.len())]);
        if a[0] == b[0] && a[2] == b[2] {
            simplified.remove(i);
        }
    }
}

/// Twice the signed area. Holes are wound the other way around, and have a negative area.
fn signed_area(vertices: &[ContourVertex]) -> i64 {
    let mut area = 0;
    let Some(mut previous) = vertices.last() else { return 0 };
    for v in vertices {
        area += v[0] as i64 * previous[2] as i64 - previous[0] as i64 * v[2] as i64;
        previous = v;
    }
    area
}

fn is_hole(vertices: &[ContourVertex]) -> bool {
    signed_area(vertices) < -1
}

struct Hole {
    contour: usize,
    min_x: i32,
    min_z: i32,
    leftmost: usize,
}

#[derive(Default)]
struct RegionContours {
    outline: Option<usize>,
    holes: Vec<Hole>,
}

/// Joins the holes of each region to its outline.
fn merge_holes(ctx: &mut BuildContext, contours: &mut [Contour], region_count: usize) {
    let holes: Vec<bool> = contours.iter().map(|contour| is_hole(&contour.vertices)).collect();
    if !holes.contains(&true) {
        return;
    }

    let mut regions: Vec<RegionContours> = Vec::new();
    regions.resize_with(region_count, Default::default);

    for (i, contour) in contours.iter().enumerate() {
        let region = &mut regions[contour.region as usize];
        if holes[i] {
            let mut leftmost = 0;
            for (j, v) in contour.vertices.iter().enumerate() {
                if (v[0], v[2]) < (contour.vertices[leftmost][0], contour.vertices[leftmost][2]) {
                    leftmost = j;
                }
            }
            let v = contour.vertices[leftmost];
            region.holes.push(Hole { contour: i, min_x: v[0], min_z: v[2], leftmost });
        } else {
            if region.outline.is_some() {
                ctx.error(format!("build_contours: multiple outlines for region {}", contour.region));
            }
            region.outline = Some(i);
        }
    }

    for (region, RegionContours { outline, holes }) in regions.iter_mut().enumerate() {
        if holes.is_empty() {
            continue;
        }
        match outline {
            Some(outline) => merge_region_holes(ctx, contours, *outline, holes),
            // This can happen when the simplified contour overlaps itself.
            None => ctx.error(format!(
                "build_contours: bad outline for region {region}, contour simplification is likely too aggressive"
            )),
        }
    }
}

#[inline(always)]
fn point(v: &ContourVertex) -> Point {
    [v[0], v[2]]
}

fn in_cone(i: usize, vertices: &[ContourVertex], p: Point) -> bool {
    let len = vertices.len();
    let v = point(&vertices[i]);
    let after = point(&vertices[next(i, len)]);
    let before = point(&vertices[prev(i, len)]);
    if is_left_or_on(before, v, after) {
        is_left(v, p, before) && is_left(p, v, after)
    } else {
        !(is_left_or_on(v, p, after) && is_left_or_on(p, v, before))
    }
}

/// Whether the segment crosses the contour, ignoring edges next to vertex `skip` and edges that share an end point.
fn segment_intersects_contour(a: Point, b: Point, skip: Option<usize>, vertices: &[ContourVertex]) -> bool {
    (0..vertices.len()).any(|k| {
        let k1 = next(k, vertices.len());
        if skip == Some(k) || skip == Some(k1) {
            return false;
        }
        let (c, d) = (point(&vertices[k]), point(&vertices[k1]));
        intersects(a, b, c, d) && a != c && b != c && a != d && b != d
    })
}

fn merge_region_holes(ctx: &mut BuildContext, contours: &mut [Contour], outline: usize, holes: &mut [Hole]) {
    holes.sort_by_key(|hole| (hole.min_x, hole.min_z));

    let mut diagonals: Vec<(usize, i64)> = Vec::new();
    for h in 0..holes.len() {
        let hole = holes[h].contour;
        let hole_len = contours[hole].vertices.len();
        let mut vertex = holes[h].leftmost;
        let mut found = None;

        for _ in 0..hole_len {
            // Diagonals can only end at outline vertices that face the vertex of the hole.
            let corner = point(&contours[hole].vertices[vertex]);
            let outline_vertices = &contours[outline].vertices;
            diagonals.clear();
            for j in 0..outline_vertices.len() {
                if in_cone(j, outline_vertices, corner) {
                    let dx = (outline_vertices[j][0] - corner[0]) as i64;
                    let dz = (outline_vertices[j][2] - corner[1]) as i64;
                    diagonals.push((j, dx * dx + dz * dz));
                }
            }

            // Take the shortest one that doesn't cross the outline or the remaining holes. This sorts lazily, and
            // orders diagonals of the same length like an exchange sort.
            found = (0..diagonals.len()).find_map(|a| {
                for b in a + 1..diagonals.len() {
                    if diagonals[a].1 > diagonals[b].1 {
                        diagonals.swap(a, b);
                    }
                }
                let j = diagonals[a].0;
                let p = point(&outline_vertices[j]);
                let blocked = segment_intersects_contour(p, corner, Some(j), outline_vertices)
                    || holes[h..]
                        .iter()
                        .any(|other| segment_intersects_contour(p, corner, None, &contours[other.contour].vertices));
                (!blocked).then_some(j)
            });
            if found.is_some() {
                break;
            }
            vertex = (vertex + 1) % hole_len;
        }

        let Some(index) = found else {
            ctx.warn("merge_holes: failed to find merge points for outline and hole");
            continue;
        };

        // Go around the outline, cross over to the hole, go around it, and return.
        let hole_vertices = std::mem::take(&mut contours[hole].vertices);
        let outline_vertices = &contours[outline].vertices;
        let mut merged = Vec::with_capacity(outline_vertices.len() + hole_vertices.len() + 2);
        for (vertices, start) in [(outline_vertices, index), (&hole_vertices, vertex)] {
            merged.extend_from_slice(&vertices[start..]);
            merged.extend_from_slice(&vertices[..=start]);
        }
        contours[outline].vertices = merged;
    }
}
