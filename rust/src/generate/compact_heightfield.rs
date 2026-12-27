use super::common::{MAX_LAYERS, NULL_AREA};
use super::context::BuildContext;
use super::heightfield::SpanColumns;
use super::workspace::{Workspace, dirty, zeroed};
use crate::geometry::point_in_poly;
use crate::math::{Box3, Vec3};

/// A missing neighbour in [`CompactHeightfield::neighbours`]: the span that stands for all of them.
pub const NOT_CONNECTED: u32 = 0;

/// The open space above walkable spans, sorted by column and from bottom to top.
///
/// Span 0 stands for a missing neighbour. It has no area, no region and no neighbours of its own, so that looking up
/// what is across an edge doesn't need a special case.
#[derive(Clone, Debug)]
pub struct CompactHeightfield {
    /// cells along x
    pub width: usize,
    /// cells along z
    pub height: usize,
    pub walkable_height_voxels: i32,
    pub walkable_climb_voxels: i32,
    pub border_size: usize,
    /// the largest value in `distances`
    pub max_distance: u16,
    /// the largest region id
    pub max_regions: u16,
    pub bounds: Box3,
    pub cell_size: f64,
    pub cell_height: f64,
    /// index of the first span of each column, followed by the end of the last one
    pub cells: Vec<u32>,
    /// floor height of each span, measured from the base of the heightfield
    pub y: Vec<u16>,
    /// free space above each span, at most 255
    pub h: Vec<u8>,
    /// region id of each span, or zero
    pub regions: Vec<u16>,
    pub areas: Vec<u8>,
    /// distance of each span to the nearest border of its area
    pub distances: Vec<u16>,
    /// index of the span reachable in each direction, or [`NOT_CONNECTED`]
    pub neighbours: Vec<[u32; 4]>,
    /// the memory that the steps work in
    pub(super) workspace: Workspace,
}

impl CompactHeightfield {
    /// The number of spans, with the one that stands for a missing neighbour.
    #[inline(always)]
    pub fn span_count(&self) -> usize {
        self.y.len()
    }

    /// The indices of the spans of a column, bottom to top.
    #[inline(always)]
    pub fn cell(&self, x: usize, z: usize) -> std::ops::Range<usize> {
        let index = x + z * self.width;
        self.cells[index] as usize..self.cells[index + 1] as usize
    }

    /// Gives up the heightfield for its memory, to use for another build.
    pub fn into_workspace(self) -> Workspace {
        let Self { cells, y, h, regions, areas, distances, neighbours, mut workspace, .. } = self;
        workspace.cells = cells;
        workspace.y = y;
        workspace.h = h;
        workspace.regions = regions;
        workspace.areas = areas;
        workspace.distances = distances;
        workspace.neighbours = neighbours;
        workspace
    }
}

pub fn build_compact_heightfield(
    ctx: &mut BuildContext,
    walkable_height_voxels: i32,
    walkable_climb_voxels: i32,
    columns: SpanColumns,
) -> CompactHeightfield {
    let (w, h) = (columns.width, columns.height);
    let mut bounds = columns.bounds;
    bounds[4] += walkable_height_voxels as f64 * columns.cell_height;
    let (cell_size, cell_height) = (columns.cell_size, columns.cell_height);
    let mut workspace = columns.into_workspace();
    let mut cells = std::mem::take(&mut workspace.cells);
    let mut y = std::mem::take(&mut workspace.y);
    let mut heights = std::mem::take(&mut workspace.h);
    let mut areas = std::mem::take(&mut workspace.areas);
    let mut neighbours = std::mem::take(&mut workspace.neighbours);
    let mut regions = std::mem::take(&mut workspace.regions);
    let mut distances = std::mem::take(&mut workspace.distances);
    let Workspace { starts, maxs, ceilings, solid_areas, .. } = &workspace;

    // Open spans are made from solid ones, and there is one more that stands for a missing neighbour.
    let capacity = maxs.len() + 1;
    cells.clear();
    cells.reserve(w * h + 1);
    let mut end = 1;
    {
        let y = dirty(&mut y, capacity);
        let heights = dirty(&mut heights, capacity);
        let areas = dirty(&mut areas, capacity);
        y[0] = 0;
        heights[0] = 0;
        areas[0] = NULL_AREA;
        let mut spans = maxs.iter().zip(ceilings).zip(solid_areas);
        for column in starts.windows(2) {
            cells.push(end as u32);
            for ((&floor, &ceiling), &area) in spans.by_ref().take((column[1] - column[0]) as usize) {
                // Which spans are walkable is hard to predict. So every span is written, and the next one overwrites
                // it when it wasn't walkable.
                y[end] = floor;
                heights[end] = (ceiling as i32 - floor as i32).clamp(0, 0xff) as u8;
                areas[end] = area;
                end += usize::from(area != NULL_AREA);
            }
        }
        cells.push(end as u32);
    }
    y.truncate(end);
    heights.truncate(end);
    areas.truncate(end);

    zeroed(&mut neighbours, end);
    let mut layers = 0;
    for z in 0..h {
        let row = &cells[z * w..(z + 1) * w + 1];
        // Every pair of columns once. First each column with the next one along x, which starts where this one ends.
        for pair in row.windows(3) {
            let (start, end, last) = (pair[0] as usize, pair[1] as usize, pair[2] as usize);
            let pair = connect(
                &y,
                &heights,
                &mut neighbours,
                start..end,
                end..last,
                2,
                walkable_height_voxels,
                walkable_climb_voxels,
            );
            layers = layers.max(pair);
        }
        if z + 1 == h {
            break;
        }
        // Then with the next one along z.
        let next_row = &cells[(z + 1) * w..(z + 2) * w + 1];
        for (column, other) in row.windows(2).zip(next_row.windows(2)) {
            let (column, other) = (column[0] as usize..column[1] as usize, other[0] as usize..other[1] as usize);
            let pair =
                connect(&y, &heights, &mut neighbours, column, other, 1, walkable_height_voxels, walkable_climb_voxels);
            layers = layers.max(pair);
        }
    }
    if layers > MAX_LAYERS as usize {
        ctx.warn(format!("build_compact_heightfield: heightfield has too many layers {layers} (max: {MAX_LAYERS})"));
    }

    // The workspace has what the last build left behind.
    zeroed(&mut regions, end);
    zeroed(&mut distances, end);

    CompactHeightfield {
        width: w,
        height: h,
        walkable_height_voxels,
        walkable_climb_voxels,
        border_size: 0,
        max_distance: 0,
        max_regions: 0,
        bounds,
        cell_size,
        cell_height,
        cells,
        y,
        h: heights,
        regions,
        areas,
        distances,
        neighbours,
        workspace,
    }
}

/// Connects the spans of a column with the ones of the column in the direction `dir`. Returns the highest layer that
/// was needed.
#[inline(always)]
fn connect(
    y: &[u16],
    h: &[u8],
    neighbours: &mut [[u32; 4]],
    column: std::ops::Range<usize>,
    other: std::ops::Range<usize>,
    dir: usize,
    walkable_height: i32,
    walkable_climb: i32,
) -> usize {
    if column.len() == 1 && other.len() == 1 {
        // Most columns have one span, and then the connection is the same both ways.
        let (i, n) = (column.start, other.start);
        let (floor, other_floor) = (y[i] as i32, y[n] as i32);
        let step = other_floor - floor;
        if step > walkable_climb || step < -walkable_climb {
            return 0;
        }
        let gap_top = (floor + h[i] as i32).min(other_floor + h[n] as i32);
        if gap_top - floor.max(other_floor) < walkable_height {
            return 0;
        }
        neighbours[i][dir] = n as u32;
        neighbours[n][dir ^ 2] = i as u32;
        return 0;
    }
    if column.is_empty() || other.is_empty() {
        return 0;
    }
    let there = connect_columns(y, h, neighbours, column.clone(), other.clone(), dir, walkable_height, walkable_climb);
    let back = connect_columns(y, h, neighbours, other, column, dir ^ 2, walkable_height, walkable_climb);
    there.max(back)
}

/// Gives each span of a column the lowest span of another column that it can reach.
fn connect_columns(
    y: &[u16],
    h: &[u8],
    neighbours: &mut [[u32; 4]],
    column: std::ops::Range<usize>,
    other: std::ops::Range<usize>,
    dir: usize,
    walkable_height: i32,
    walkable_climb: i32,
) -> usize {
    let mut layers = 0;
    for i in column {
        let floor = y[i] as i32;
        let ceiling = floor + h[i] as i32;
        for n in other.clone() {
            // The step has to be low enough to climb, and the gap high enough to walk through. Spans are sorted by
            // height, so the ones after a span that is too high are too high as well.
            let other_floor = y[n] as i32;
            let step = other_floor - floor;
            if step > walkable_climb {
                break;
            }
            if step < -walkable_climb {
                continue;
            }
            if ceiling.min(other_floor + h[n] as i32) - floor.max(other_floor) < walkable_height {
                continue;
            }
            let layer = n - other.start;
            layers = layers.max(layer);
            if layer > MAX_LAYERS as usize {
                continue;
            }
            neighbours[i][dir] = n as u32;
            break;
        }
    }
    layers
}

/// Finds how far each span is from the nearest span that starts at 0, moving 2 for a straight step and 3 for a diagonal
/// one. `start` gets a span and its neighbours, and returns what the span starts at. What is in `distances` before
/// doesn't matter.
///
/// With `SKIP`, spans at 0 are left out. They get 0 without that too, so this only changes how long it takes: which
/// spans those are is hard to predict, but there can be many of them.
///
/// Spans of a column never connect to each other, so visiting spans in index order is the same as visiting cells.
#[inline(always)]
pub(super) fn spread_distances<const SKIP: bool>(
    neighbours: &[[u32; 4]],
    distances: &mut [u16],
    start: impl Fn(usize, &[u32; 4]) -> u32,
) {
    assert_eq!(neighbours.len(), distances.len());
    let Some(missing) = distances.first_mut() else { return };
    // A missing neighbour is far away from everything.
    *missing = 0xffff;

    // Forwards, from the spans before a span: the ones to the left and below it, and the two diagonal ones below it.
    // Nothing reads the distance of a span before this pass gets to it, so what a span starts at can be found out here
    // instead of in a pass before this one.
    //
    // Each span waits for the distance of the one before it, which is the slowest part. So that one stays in `previous`,
    // to not read it from memory right after writing it.
    let mut previous = 0xffff;
    for i in 1..distances.len() {
        let span = &neighbours[i];
        let current = start(i, span);
        if SKIP && current == 0 {
            previous = 0;
            distances[i] = 0;
            continue;
        }
        let [left, _, _, down] = span.map(|n| n as usize);
        let a = distances[down] as u32 + 2;
        let b = distances[neighbours[left][3] as usize] as u32 + 3;
        let c = distances[neighbours[down][2] as usize] as u32 + 3;
        let rest = current.min(a).min(b.min(c));
        let straight = if left == i - 1 { previous } else { distances[left] as u32 } + 2;
        previous = straight.min(rest);
        distances[i] = previous as u16;
    }
    // Backwards, from the spans after a span: the ones to the right and above it, and the two diagonal ones above it.
    let mut previous = 0xffff;
    for i in (1..distances.len()).rev() {
        let current = distances[i] as u32;
        if SKIP && current == 0 {
            previous = 0;
            continue;
        }
        let [_, up, right, _] = neighbours[i].map(|n| n as usize);
        let a = distances[up] as u32 + 2;
        let b = distances[neighbours[right][1] as usize] as u32 + 3;
        let c = distances[neighbours[up][0] as usize] as u32 + 3;
        let rest = current.min(a).min(b.min(c));
        let straight = if right == i + 1 { previous } else { distances[right] as u32 } + 2;
        previous = straight.min(rest);
        distances[i] = previous as u16;
    }
}

/// Finds how far each span is from a span that isn't walkable or from an edge, in `scratch`. At most 255.
fn distances_to_boundary<'a>(areas: &[u8], neighbours: &[[u32; 4]], scratch: &'a mut Vec<u16>) -> &'a [u16] {
    assert_eq!(areas.len(), neighbours.len());
    let distances = dirty(scratch, areas.len());
    // Walkable spans with a walkable span on every side start far away, and the others at 0.
    spread_distances::<false>(neighbours, distances, |i, span| {
        let is_inside =
            (areas[i] != NULL_AREA) & span.iter().fold(true, |all, &n| all & (areas[n as usize] != NULL_AREA));
        if is_inside { 255 } else { 0 }
    });
    distances
}

/// Removes walkable space closer than `walkable_radius_voxels` to an obstacle or edge.
pub fn erode_walkable_area(walkable_radius_voxels: i32, chf: &mut CompactHeightfield) {
    let distances = distances_to_boundary(&chf.areas, &chf.neighbours, &mut chf.workspace.scratch);
    // Distances are at most 255.
    let min_distance = (walkable_radius_voxels * 2).clamp(0, u16::MAX as i32) as u16;
    if let Some(areas) = chf.areas.get_mut(1..) {
        clear_closer(areas, &distances[1..], min_distance);
    }
}

/// Makes the spans with a distance below `min_distance` not walkable.
///
/// Which spans are too close is hard to predict. So every area is written, as it is or as 0, which is done for many
/// spans at once. As a function of its own, the two lists are known to be apart.
#[inline(never)]
fn clear_closer(areas: &mut [u8], distances: &[u16], min_distance: u16) {
    const { assert!(NULL_AREA == 0) };
    for (area, &distance) in areas.iter_mut().zip(distances) {
        *area &= ((distance >= min_distance) as u8).wrapping_neg();
    }
}

#[derive(Clone, Copy, Debug)]
pub struct WalkableRadiusThreshold {
    pub area: u8,
    pub walkable_radius_voxels: i32,
}

/// Erodes for the smallest agent, and marks space that is too narrow for larger ones with the area id of the
/// smallest threshold it fails, so that query filters can exclude it.
pub fn erode_and_mark_walkable_areas(
    base_walkable_radius_voxels: i32,
    thresholds: &[WalkableRadiusThreshold],
    chf: &mut CompactHeightfield,
) {
    let mut thresholds = thresholds.to_vec();
    thresholds.sort_by_key(|t| t.walkable_radius_voxels);

    let distances = distances_to_boundary(&chf.areas, &chf.neighbours, &mut chf.workspace.scratch);
    for (area, &distance) in chf.areas.iter_mut().zip(distances).skip(1) {
        let distance = distance as i32;
        if distance < base_walkable_radius_voxels * 2 {
            *area = NULL_AREA;
        } else if let Some(t) = thresholds.iter().find(|t| distance < t.walkable_radius_voxels * 2) {
            *area = t.area;
        }
    }
}

/// Sets the area of walkable spans with a floor inside `bounds`, in columns for which `contains(x, z)` holds for the
/// world position of the column center.
fn mark_area(chf: &mut CompactHeightfield, bounds: &Box3, area: u8, contains: impl Fn(f64, f64) -> bool) {
    let origin = [chf.bounds[0], chf.bounds[1], chf.bounds[2]];
    let to_cell = |v: f64, axis: usize, size: f64| ((v - origin[axis]) / size).floor() as i32;
    let min_x = to_cell(bounds[0], 0, chf.cell_size);
    let min_y = to_cell(bounds[1], 1, chf.cell_height);
    let min_z = to_cell(bounds[2], 2, chf.cell_size);
    let max_x = to_cell(bounds[3], 0, chf.cell_size);
    let max_y = to_cell(bounds[4], 1, chf.cell_height);
    let max_z = to_cell(bounds[5], 2, chf.cell_size);

    for z in min_z.max(0)..=max_z.min(chf.height as i32 - 1) {
        for x in min_x.max(0)..=max_x.min(chf.width as i32 - 1) {
            if !contains(origin[0] + (x as f64 + 0.5) * chf.cell_size, origin[2] + (z as f64 + 0.5) * chf.cell_size) {
                continue;
            }
            for i in chf.cell(x as usize, z as usize) {
                let y = chf.y[i] as i32;
                if y >= min_y && y <= max_y && chf.areas[i] != NULL_AREA {
                    chf.areas[i] = area;
                }
            }
        }
    }
}

/// Sets the area of walkable spans in every column touched by a box.
pub fn mark_box_area(bounds: &Box3, area: u8, chf: &mut CompactHeightfield) {
    mark_area(chf, bounds, area, |_, _| true);
}

/// Sets the area of walkable spans inside a box rotated around the y axis.
pub fn mark_rotated_box_area(
    center: Vec3,
    half_extents: Vec3,
    angle_radians: f64,
    area: u8,
    chf: &mut CompactHeightfield,
) {
    let (sin, cos) = (angle_radians.sin(), angle_radians.cos());
    let [hx, hy, hz] = half_extents;

    let mut bounds =
        [f64::INFINITY, center[1] - hy, f64::INFINITY, f64::NEG_INFINITY, center[1] + hy, f64::NEG_INFINITY];
    for [x, z] in [[-hx, -hz], [hx, -hz], [hx, hz], [-hx, hz]] {
        let world_x = center[0] + cos * x - sin * z;
        let world_z = center[2] + sin * x + cos * z;
        bounds[0] = bounds[0].min(world_x);
        bounds[2] = bounds[2].min(world_z);
        bounds[3] = bounds[3].max(world_x);
        bounds[5] = bounds[5].max(world_z);
    }

    mark_area(chf, &bounds, area, |x, z| {
        let (dx, dz) = (x - center[0], z - center[2]);
        (cos * dx - sin * dz).abs() <= hx && (sin * dx + cos * dz).abs() <= hz
    });
}

/// Sets the area of walkable spans inside a vertical prism over the convex polygon `verts`.
pub fn mark_convex_poly_area(verts: &[Vec3], min_y: f64, max_y: f64, area: u8, chf: &mut CompactHeightfield) {
    let Some(first) = verts.first() else { return };
    let mut bounds = [first[0], min_y, first[2], first[0], max_y, first[2]];
    for v in verts {
        bounds[0] = bounds[0].min(v[0]);
        bounds[2] = bounds[2].min(v[2]);
        bounds[3] = bounds[3].max(v[0]);
        bounds[5] = bounds[5].max(v[2]);
    }
    mark_area(chf, &bounds, area, |x, z| point_in_poly([x, 0.0, z], verts));
}

/// Sets the area of walkable spans inside an upright cylinder standing on `position`.
pub fn mark_cylinder_area(position: Vec3, radius: f64, height: f64, area: u8, chf: &mut CompactHeightfield) {
    let [px, py, pz] = position;
    let bounds = [px - radius, py, pz - radius, px + radius, py + height, pz + radius];
    let radius_sqr = radius * radius;
    mark_area(chf, &bounds, area, |x, z| {
        let (dx, dz) = (x - px, z - pz);
        dx * dx + dz * dz < radius_sqr
    });
}

/// Replaces the area of each walkable span with the median of its 3x3 neighbourhood, to remove noise.
pub fn median_filter_walkable_area(chf: &mut CompactHeightfield) {
    let source = chf.areas.clone();
    for ((target, &area), span) in chf.areas.iter_mut().zip(&source).zip(&chf.neighbours).skip(1) {
        if area == NULL_AREA {
            continue;
        }
        let mut nearby = [area; 9];
        for (dir, &a) in span.iter().enumerate() {
            let b = chf.neighbours[a as usize][(dir + 1) & 3];
            if source[a as usize] != NULL_AREA {
                nearby[dir * 2] = source[a as usize];
            }
            if source[b as usize] != NULL_AREA {
                nearby[dir * 2 + 1] = source[b as usize];
            }
        }
        nearby.sort_unstable();
        *target = nearby[4];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spreads_the_same_distances_with_and_without_skipping() {
        // A grid with a span in every cell, after the span that stands for a missing neighbour.
        let (width, height) = (23, 17);
        let span = |x: i32, z: i32| if x < 0 || z < 0 || x >= width || z >= height { 0 } else { 1 + x + z * width };
        let mut neighbours = vec![[0; 4]];
        for z in 0..height {
            for x in 0..width {
                neighbours.push([span(x - 1, z), span(x, z + 1), span(x + 1, z), span(x, z - 1)].map(|n| n as u32));
            }
        }
        let count = neighbours.len();

        let mut seed = 7_u32;
        for zeros_in in [2, 5, 40, 1000] {
            let starts: Vec<u16> = (0..count)
                .map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    if (seed >> 8).is_multiple_of(zeros_in) { 0 } else { 0xffff }
                })
                .collect();

            // The plain way: from the spans before each span, and then from the ones after it.
            let mut expected = starts.clone();
            expected[0] = 0xffff;
            let closer = |distances: &[u16], i: usize, straight: [usize; 2], diagonal: [(usize, usize); 2]| {
                let mut distance = distances[i] as u32;
                for dir in straight {
                    distance = distance.min(distances[neighbours[i][dir] as usize] as u32 + 2);
                }
                for (dir, turn) in diagonal {
                    let n = neighbours[neighbours[i][dir] as usize][turn] as usize;
                    distance = distance.min(distances[n] as u32 + 3);
                }
                distance as u16
            };
            for i in 1..count {
                expected[i] = closer(&expected, i, [0, 3], [(0, 3), (3, 2)]);
            }
            for i in (1..count).rev() {
                expected[i] = closer(&expected, i, [2, 1], [(2, 1), (1, 0)]);
            }

            // What was in the distances before doesn't matter.
            let mut skipping = vec![0xaaaa; count];
            spread_distances::<true>(&neighbours, &mut skipping, |i, _| starts[i] as u32);
            assert_eq!(skipping, expected, "skipping, a zero in {zeros_in}");
            let mut plain = vec![0x5555; count];
            spread_distances::<false>(&neighbours, &mut plain, |i, _| starts[i] as u32);
            assert_eq!(plain, expected, "not skipping, a zero in {zeros_in}");
        }
    }
}
