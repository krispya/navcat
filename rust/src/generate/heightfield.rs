use super::common::MAX_HEIGHT;
use super::context::BuildContext;
use super::workspace::Workspace;
use crate::math::{Box3, Vec3, clamp, max3, min3, vertex};

const SPAN_MAX_HEIGHT: f64 = 0x1fff as f64;

/// The end of a column's span list.
pub const NO_SPAN: u32 = u32::MAX;

/// A solid vertical interval in a heightfield column.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// index of the span above, or [`NO_SPAN`]
    pub next: u32,
    pub min: u16,
    pub max: u16,
    pub area: u8,
}

/// Collects the solid spans of every cell of a grid while shapes are rasterized. Spans live in one pool, linked bottom
/// to top per column.
#[derive(Clone, Debug)]
pub struct Heightfield {
    /// cells along x
    pub width: usize,
    /// cells along z
    pub height: usize,
    pub bounds: Box3,
    pub cell_size: f64,
    pub cell_height: f64,
    /// lowest span of each column, or [`NO_SPAN`]
    columns: Vec<u32>,
    pool: Vec<Span>,
    /// head of the list of unused pool entries
    free: u32,
    /// the memory of what is made from this heightfield
    workspace: Workspace,
}

/// The number of cells along x and z needed to cover `bounds`.
pub fn calculate_grid_size(bounds: &Box3, cell_size: f64) -> (usize, usize) {
    (
        ((bounds[3] - bounds[0]) / cell_size + 0.5).floor() as usize,
        ((bounds[5] - bounds[2]) / cell_size + 0.5).floor() as usize,
    )
}

impl Heightfield {
    /// An empty heightfield with memory of its own.
    pub fn new(width: usize, height: usize, bounds: Box3, cell_size: f64, cell_height: f64) -> Self {
        Self::with_workspace(Workspace::new(), width, height, bounds, cell_size, cell_height)
    }

    /// An empty heightfield in the memory of an earlier build, which [`into_workspace`](Self::into_workspace) of the
    /// last heightfield of that build returns.
    pub fn with_workspace(
        mut workspace: Workspace,
        width: usize,
        height: usize,
        bounds: Box3,
        cell_size: f64,
        cell_height: f64,
    ) -> Self {
        let mut columns = std::mem::take(&mut workspace.columns);
        columns.clear();
        columns.resize(width * height, NO_SPAN);
        let mut pool = std::mem::take(&mut workspace.pool);
        pool.clear();
        pool.reserve(width * height);
        Self { width, height, bounds, cell_size, cell_height, columns, pool, free: NO_SPAN, workspace }
    }

    /// Gives up the heightfield for its memory, to use for another build.
    pub fn into_workspace(self) -> Workspace {
        let Self { columns, pool, mut workspace, .. } = self;
        workspace.columns = columns;
        workspace.pool = pool;
        workspace
    }

    /// Sorts the spans by column, for the filters.
    pub fn into_columns(self) -> SpanColumns {
        let Self { width, height, bounds, cell_size, cell_height, columns, pool, mut workspace, .. } = self;
        let mut starts = std::mem::take(&mut workspace.starts);
        let mut mins = std::mem::take(&mut workspace.mins);
        let mut maxs = std::mem::take(&mut workspace.maxs);
        let mut ceilings = std::mem::take(&mut workspace.ceilings);
        let mut areas = std::mem::take(&mut workspace.solid_areas);
        starts.clear();
        starts.reserve(columns.len() + 1);
        // Merged spans leave some slots unused.
        for spans in [&mut mins, &mut maxs, &mut ceilings] {
            spans.clear();
            spans.reserve(pool.len());
        }
        areas.clear();
        areas.reserve(pool.len());

        for &head in &columns {
            starts.push(mins.len() as u32);
            let mut next = pool.get(head as usize);
            while let Some(span) = next {
                next = pool.get(span.next as usize);
                mins.push(span.min);
                maxs.push(span.max);
                areas.push(span.area);
                ceilings.push(next.map_or(MAX_HEIGHT as u16, |above| above.min));
            }
        }
        starts.push(mins.len() as u32);

        workspace.columns = columns;
        workspace.pool = pool;
        SpanColumns { width, height, bounds, cell_size, cell_height, starts, mins, maxs, ceilings, areas, workspace }
    }

    /// The spans of a column, bottom to top.
    #[inline]
    pub fn column(&self, x: usize, z: usize) -> impl Iterator<Item = &Span> {
        let mut index = self.columns[x + z * self.width];
        std::iter::from_fn(move || {
            let span = self.pool.get(index as usize)?;
            index = span.next;
            Some(span)
        })
    }

    /// Adds a span, merging it with every span it touches. When the tops are within `merge_threshold` of each other,
    /// the higher area id wins.
    #[inline]
    pub fn add_span(&mut self, x: usize, z: usize, min: u16, max: u16, area: u8, merge_threshold: i32) {
        let column = x + z * self.width;
        let mut span = Span { next: NO_SPAN, min, max, area };

        let mut previous = NO_SPAN;
        let mut current = self.columns[column];

        // Skip the spans below the new one.
        while current != NO_SPAN {
            let s = self.pool[current as usize];
            if s.max >= span.min {
                break;
            }
            previous = current;
            current = s.next;
        }

        // Absorb the spans it touches, reusing the slot of the first.
        let mut slot = NO_SPAN;
        while current != NO_SPAN {
            let s = self.pool[current as usize];
            if s.min > span.max {
                break;
            }
            span.min = span.min.min(s.min);
            span.max = span.max.max(s.max);
            if (span.max as i32 - s.max as i32).abs() <= merge_threshold {
                span.area = span.area.max(s.area);
            }
            if slot == NO_SPAN {
                slot = current;
            } else {
                self.pool[current as usize].next = self.free;
                self.free = current;
            }
            current = s.next;
        }

        span.next = current;
        if slot != NO_SPAN {
            self.pool[slot as usize] = span;
        } else if self.free != NO_SPAN {
            slot = self.free;
            self.free = self.pool[slot as usize].next;
            self.pool[slot as usize] = span;
        } else {
            slot = self.pool.len() as u32;
            self.pool.push(span);
        }

        if previous == NO_SPAN {
            self.columns[column] = slot;
        } else {
            self.pool[previous as usize].next = slot;
        }
    }

    /// Rasterizes one triangle.
    pub fn rasterize_triangle(&mut self, v0: Vec3, v1: Vec3, v2: Vec3, area: u8, merge_threshold: i32) {
        let min = min3(min3(v0, v1), v2);
        let max = max3(max3(v0, v1), v2);
        let bounds = self.bounds;
        if !crate::math::boxes_intersect(&[min[0], min[1], min[2], max[0], max[1], max[2]], &bounds) {
            return;
        }

        let h = self.height as i32;
        let cs = self.cell_size;
        let ics = 1.0 / cs;

        // Start at -1 rather than 0, to cut the polygon properly at the start of the grid.
        let z0 = (((min[2] - bounds[2]) * ics).floor() as i32).min(h - 1).max(-1);
        let z1 = (((max[2] - bounds[2]) * ics).floor() as i32).min(h - 1).max(0);

        let mut rest = Polygon::from_triangle(v0, v1, v2);
        let mut next_rest = Polygon::EMPTY;
        let mut row = Polygon::EMPTY;

        for z in z0..=z1 {
            if rest.len == 0 {
                break;
            }
            let offset = bounds[2] + z as f64 * cs + cs;
            // Whether everything that is left is in this row.
            let is_last = z == z1 && max[2] <= offset;
            let part = if is_last {
                &rest
            } else {
                // Cut off the row, and keep the rest for the next ones.
                divide::<2>(&rest, &mut row, &mut next_rest, offset);
                &row
            };
            if part.len >= 3 && z >= 0 {
                self.rasterize_row(part, z as usize, area, merge_threshold);
            }
            if is_last {
                break;
            }
            std::mem::swap(&mut rest, &mut next_rest);
        }
    }

    /// Adds a span for every cell that a polygon inside a row touches.
    #[inline(always)]
    fn rasterize_row(&mut self, row: &Polygon, z: usize, area: u8, merge_threshold: i32) {
        let bounds = self.bounds;
        let by = bounds[4] - bounds[1];
        let ich = 1.0 / self.cell_height;
        cut_cells(row, bounds[0], self.cell_size, self.width as i32, |x, bottom, top| {
            let span_min = bottom - bounds[1];
            let span_max = top - bounds[1];
            if span_max < 0.0 || span_min > by {
                return;
            }
            let span_min = span_min.max(0.0);
            let span_max = span_max.min(by);

            // Snap the span to the height grid.
            let min_cell = clamp((span_min * ich).floor(), 0.0, SPAN_MAX_HEIGHT);
            let max_cell = clamp((span_max * ich).ceil(), min_cell + 1.0, SPAN_MAX_HEIGHT);
            self.add_span(x as usize, z, min_cell as u16, max_cell as u16, area, merge_threshold);
        });
    }

    pub(crate) fn add_clamped_span(&mut self, x: usize, z: usize, min: f64, max: f64, area: u8, merge_threshold: i32) {
        let min = clamp(min, 0.0, SPAN_MAX_HEIGHT);
        let max = clamp(max, min + 1.0, SPAN_MAX_HEIGHT);
        self.add_span(x, z, min as u16, max as u16, area, merge_threshold);
    }
}

/// A triangle clipped by up to 4 planes has at most 7 vertices, plus one for the vertex on the dividing line.
#[derive(Clone, Copy)]
struct Polygon {
    verts: [Vec3; 8],
    len: usize,
}

impl Polygon {
    const EMPTY: Self = Self { verts: [[0.0; 3]; 8], len: 0 };

    #[inline(always)]
    fn from_triangle(v0: Vec3, v1: Vec3, v2: Vec3) -> Self {
        let mut poly = Self::EMPTY;
        poly.verts[0] = v0;
        poly.verts[1] = v1;
        poly.verts[2] = v2;
        poly.len = 3;
        poly
    }

    #[inline(always)]
    fn push(&mut self, v: Vec3) {
        // The mask never changes the index, it removes the bounds check.
        self.verts[self.len & 7] = v;
        self.len += 1;
    }
}

/// What is left of a polygon after cutting it down to one cell.
struct CellRange {
    len: usize,
    min_y: f64,
    max_y: f64,
}

/// The part of a triangle in one row of cells, which is cut into cells along x. Only needs x and y.
struct Slice {
    /// The vertices in order. When `is_cut`, the first two are where the last cut crossed the polygon.
    verts: [[f64; 2]; 8],
    len: usize,
    is_cut: bool,
    /// the lowest x of the vertices after the first two
    next_x: f64,
}

impl Slice {
    #[inline(always)]
    fn new(row: &Polygon) -> Self {
        Self { verts: row.verts.map(|v| [v[0], v[1]]), len: row.len, is_cut: false, next_x: 0.0 }
    }

    /// Cuts off the cells from `x` on, until one that contains a corner of the polygon. Returns the x of that cell.
    ///
    /// These cells have 4 vertices: where the last cut crossed two edges, and where the next one does. So only those
    /// two edges are needed, and most cells are done here.
    #[inline(always)]
    fn cut_strip(
        &mut self,
        mut x: i32,
        last_x: i32,
        origin_x: f64,
        cell_size: f64,
        add: &mut impl FnMut(i32, f64, f64),
    ) -> i32 {
        // Where the last cut crossed the polygon, and the vertices before and after that.
        let [mut start, mut end, after, ..] = self.verts;
        let before = self.verts[(self.len - 1) & 7];
        while x <= last_x {
            let offset = origin_x + x as f64 * cell_size + cell_size;
            if !(offset < self.next_x && start[0] < offset && end[0] < offset) {
                break;
            }
            // These are the same steps as in `split`, which has to give the same rounding errors.
            let cross = |b: [f64; 2], a: [f64; 2]| {
                let (delta_b, delta_a) = (offset - b[0], offset - a[0]);
                let s = delta_b / (delta_b - delta_a);
                [b[0] + (a[0] - b[0]) * s, b[1] + (a[1] - b[1]) * s]
            };
            let (next_start, next_end) = (cross(before, start), cross(end, after));
            let bottom = start[1].min(end[1]).min(next_start[1].min(next_end[1]));
            let top = start[1].max(end[1]).max(next_start[1].max(next_end[1]));
            start = next_start;
            end = next_end;
            add(x, bottom, top);
            x += 1;
        }
        self.verts[0] = start;
        self.verts[1] = end;
        x
    }

    /// Cuts off the part with an x up to `offset`.
    fn cut_corner(&mut self, offset: f64) -> CellRange {
        let mut cell = CellRange { len: 0, min_y: f64::INFINITY, max_y: f64::NEG_INFINITY };
        let mut rest = [[0.0; 2]; 8];
        let mut len = 0;
        // Where the polygon goes from above the cut to below it.
        let mut start = None;
        split::<0, 2>(
            &self.verts,
            self.len,
            offset,
            |v| {
                cell.len += 1;
                cell.min_y = cell.min_y.min(v[1]);
                cell.max_y = cell.max_y.max(v[1]);
            },
            |v, is_start| {
                if is_start {
                    start = Some(len);
                }
                rest[len & 7] = v;
                len += 1;
            },
        );
        self.verts = rest;
        self.len = len;
        self.is_cut = false;
        if let (Some(start), 3..=8) = (start, len) {
            // The order of the vertices matters, but not which one is first.
            self.verts[..len].rotate_left(start);
            self.is_cut = true;
            self.next_x = self.verts[2..len].iter().fold(f64::INFINITY, |min, v| min.min(v[0]));
        }
        cell
    }
}

/// Cuts the part of a triangle in one row into the cells of a grid along x. Calls `add` with the x of each cell that it
/// touches, and the lowest and highest y in that cell.
#[inline(always)]
fn cut_cells(row: &Polygon, origin_x: f64, cell_size: f64, width: i32, mut add: impl FnMut(i32, f64, f64)) {
    let ics = 1.0 / cell_size;
    let mut min_x = row.verts[0][0];
    let mut max_x = min_x;
    for v in &row.verts[1..row.len] {
        min_x = min_x.min(v[0]);
        max_x = max_x.max(v[0]);
    }
    let x0 = ((min_x - origin_x) * ics).floor() as i32;
    let x1 = ((max_x - origin_x) * ics).floor() as i32;
    if x1 < 0 || x0 >= width {
        return;
    }
    let x1 = x1.min(width - 1).max(0);

    let mut slice = Slice::new(row);
    // Start at -1 rather than 0, to cut the polygon properly at the start of the grid.
    let mut x = x0.max(-1);
    while x <= x1 {
        let offset = origin_x + x as f64 * cell_size + cell_size;
        if x == x1 && max_x <= offset {
            // Everything that is left is in this cell.
            if let Some(verts @ [_, _, _, ..]) = slice.verts.get(..slice.len) {
                let bottom = verts.iter().fold(f64::INFINITY, |min, v| min.min(v[1]));
                let top = verts.iter().fold(f64::NEG_INFINITY, |max, v| max.max(v[1]));
                add(x, bottom, top);
            }
            return;
        }
        let cell = slice.cut_corner(offset);
        if cell.len >= 3 && x >= 0 {
            add(x, cell.min_y, cell.max_y);
        }
        x += 1;
        if slice.is_cut {
            x = slice.cut_strip(x, x1, origin_x, cell_size, &mut add);
        }
    }
}

/// Splits a convex polygon at `offset` along `AXIS`, into the part below and the part above.
#[inline(always)]
fn divide<const AXIS: usize>(poly: &Polygon, below: &mut Polygon, above: &mut Polygon, offset: f64) {
    below.len = 0;
    above.len = 0;
    split::<AXIS, 3>(&poly.verts, poly.len, offset, |v| below.push(v), |v, _| above.push(v));
}

/// `above` is also told whether the vertex is where the polygon crosses from above to below.
#[inline(always)]
fn split<const AXIS: usize, const N: usize>(
    verts: &[[f64; N]; 8],
    len: usize,
    offset: f64,
    mut below: impl FnMut([f64; N]),
    mut above: impl FnMut([f64; N], bool),
) {
    if len == 0 || len > 8 {
        return;
    }
    let mut b = verts[len - 1];
    let mut delta_b = offset - b[AXIS];
    for &a in &verts[..len] {
        let delta_a = offset - a[AXIS];
        if (delta_a >= 0.0) != (delta_b >= 0.0) {
            // The edge crosses the dividing line. The crossing point goes to both parts.
            let s = delta_b / (delta_b - delta_a);
            let c = std::array::from_fn(|i| b[i] + (a[i] - b[i]) * s);
            below(c);
            above(c, delta_a >= 0.0);
            // A vertex on the dividing line was just added.
            if delta_a > 0.0 {
                below(a);
            } else if delta_a < 0.0 {
                above(a, false);
            }
        } else if delta_a >= 0.0 {
            below(a);
            if delta_a == 0.0 {
                above(a, false);
            }
        } else {
            above(a, false);
        }
        b = a;
        delta_b = delta_a;
    }
}

/// Rasterizes an indexed triangle mesh. `areas` holds one area id per triangle.
pub fn rasterize_triangles<T: Copy + Into<f64>>(
    ctx: &mut BuildContext,
    heightfield: &mut Heightfield,
    vertices: &[T],
    indices: &[u32],
    areas: &[u8],
    merge_threshold: i32,
) {
    ctx.time("RASTERIZE_TRIANGLES", |_| {
        for (tri, &area) in indices.as_chunks::<3>().0.iter().zip(areas) {
            heightfield.rasterize_triangle(
                vertex(vertices, tri[0] as usize),
                vertex(vertices, tri[1] as usize),
                vertex(vertices, tri[2] as usize),
                area,
                merge_threshold,
            );
        }
    });
}

/// The solid spans of a heightfield, sorted by column and from bottom to top.
#[derive(Clone, Debug)]
pub struct SpanColumns {
    /// cells along x
    pub width: usize,
    /// cells along z
    pub height: usize,
    pub bounds: Box3,
    pub cell_size: f64,
    pub cell_height: f64,
    /// the first span of each column, followed by the number of spans
    pub starts: Vec<u32>,
    pub mins: Vec<u16>,
    pub maxs: Vec<u16>,
    /// the bottom of the span above, or [`MAX_HEIGHT`]
    pub ceilings: Vec<u16>,
    pub areas: Vec<u8>,
    /// the memory of what is made from these spans
    pub(super) workspace: Workspace,
}

impl SpanColumns {
    /// The indices of the spans of a column, bottom to top.
    #[inline(always)]
    pub fn column(&self, x: usize, z: usize) -> std::ops::Range<usize> {
        let index = x + z * self.width;
        self.starts[index] as usize..self.starts[index + 1] as usize
    }

    /// Gives up the spans for their memory, to use for another build.
    pub fn into_workspace(self) -> Workspace {
        let Self { starts, mins, maxs, ceilings, areas, mut workspace, .. } = self;
        workspace.starts = starts;
        workspace.mins = mins;
        workspace.maxs = maxs;
        workspace.ceilings = ceilings;
        workspace.solid_areas = areas;
        workspace
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The cells without corners are cut in a simpler way, which has to give the same result as cutting the polygon in
    /// general.
    #[test]
    fn strips_are_cut_like_a_polygon() {
        let mut state = 1u32;
        let mut random = || {
            state = (state as u64 * 48271 % 0x7fff_ffff) as u32;
            state as f64 / 0x7fff_ffff as f64
        };
        let mut count = 0;
        for _ in 0..2000 {
            let mut point = || [random() * 20.0, random() * 5.0, random()];
            let polygon = Polygon::from_triangle(point(), point(), point());
            let mut cells = Vec::new();
            cut_cells(&polygon, 0.0, 1.0, 20, |x, bottom, top| cells.push((x, bottom, top)));

            let mut reference = Slice::new(&polygon);
            let mut expected = Vec::new();
            for x in 0..20 {
                let cell = reference.cut_corner((x + 1) as f64);
                if cell.len >= 3 {
                    expected.push((x, cell.min_y, cell.max_y));
                }
            }
            assert_eq!(cells, expected);
            count += cells.len();
        }
        assert!(count > 10000);
    }
}
