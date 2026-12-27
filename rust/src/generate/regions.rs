use super::BuildError;
use super::common::{BORDER_REG, NULL_AREA};
use super::compact_heightfield::{CompactHeightfield, NOT_CONNECTED, spread_distances};
use super::context::BuildContext;
use super::contours::CycleDetector;
use super::workspace::{dirty, zeroed};

const EXPAND_ITERATIONS: usize = 8;
/// Leftover spans are sorted in between the others every time this many levels of 2 were processed.
const SORT_INTERVAL: i32 = 8;

/// Whether the distance field leaves out the spans that are at the border of their area. Natively that is faster where
/// there are many of them, and as WebAssembly it is slower.
const SKIP_ZEROS: bool = !cfg!(target_family = "wasm");

/// Computes how far each span is from the border of its area. Needed by [`build_regions`].
pub fn build_distance_field(chf: &mut CompactHeightfield) {
    let CompactHeightfield { areas, neighbours, distances, workspace, .. } = chf;
    assert_eq!(areas.len(), neighbours.len());
    let source = dirty(&mut workspace.scratch, areas.len());
    // Spans with a neighbour of the same area on every side start far away, and the others at 0.
    spread_distances::<{ SKIP_ZEROS }>(neighbours, source, |i, span| {
        let area = areas[i];
        let [a, b, c, d] = span.map(|n| n as usize);
        let missing = NOT_CONNECTED as usize;
        let is_connected = (a != missing) & (b != missing) & (c != missing) & (d != missing);
        let other_areas = (areas[a] ^ area) | (areas[b] ^ area) | (areas[c] ^ area) | (areas[d] ^ area);
        if is_connected & (other_areas == 0) { 0xffff } else { 0 }
    });
    chf.max_distance = box_blur(neighbours, source, distances);
}

/// Averages each distance with the 8 around it. Returns the largest distance before that.
fn box_blur(neighbours: &[[u32; 4]], source: &mut [u16], target: &mut [u16]) -> u16 {
    assert_eq!(source.len(), target.len());
    let mut max = 0;
    for i in 1..source.len() {
        let center = source[i];
        max = max.max(center);
        if center <= 2 {
            target[i] = center;
            continue;
        }
        // Missing neighbours are span 0, and they count as the span itself.
        source[0] = center;
        let [a, b, c, d] = neighbours[i].map(|n| n as usize);
        let at = |n: usize, dir: usize| source[neighbours[n][dir] as usize] as u32;
        let straight = source[a] as u32 + source[b] as u32 + source[c] as u32 + source[d] as u32;
        let diagonal = at(a, 1) + at(b, 2) + at(c, 3) + at(d, 0);
        target[i] = ((center as u32 + straight + diagonal + 5) / 9) as u16;
    }
    max
}

/// While partitioning, every span has a label: the region it was assigned to in the low 16 bits, and the distance from
/// where that region started in the high ones.
const DISTANCE_SHIFT: u32 = 16;

#[inline(always)]
fn region_of(label: u32) -> u16 {
    label as u16
}

/// Partitions the walkable space into regions with watershed partitioning.
pub fn build_regions(
    ctx: &mut BuildContext,
    chf: &mut CompactHeightfield,
    border_size: usize,
    min_region_area: usize,
    merge_region_area: usize,
) -> Result<(), BuildError> {
    chf.border_size = border_size;
    let CompactHeightfield { width, height, cells, areas, distances, neighbours, regions, workspace, .. } = chf;
    let span_count = areas.len();
    zeroed(&mut workspace.labels, span_count);
    let labels = &mut workspace.labels[..];
    let mut next_region =
        paint_borders(*width, *height, border_size, cells, areas, |i, region| labels[i] = region as u32);

    // Sort the spans without a region by level, which is half of their distance. The spans of a level are the ones from
    // `starts[level + 1]` to `starts[level]` at the start of the queue, so that the highest level comes first.
    let first_level = ((chf.max_distance as i32 + 1) >> 1) - 1;
    // The first level includes the spans with the maximum distance.
    let last_level = first_level.max(0) as usize;
    let level_of = |i: usize| last_level.min((distances[i] >> 1) as usize);
    zeroed(&mut workspace.level_starts, last_level + 2);
    let starts = &mut workspace.level_starts[..];
    for i in 1..span_count {
        if areas[i] != NULL_AREA && labels[i] == 0 {
            starts[level_of(i)] += 1;
        }
    }
    for level in (0..=last_level).rev() {
        starts[level] += starts[level + 1];
    }
    // The other two lists in the queue: the spans that are being worked on, and the ones that didn't get a region
    // before.
    let queue = dirty(&mut workspace.queue, span_count * 3);
    let (sorted, lists) = queue.split_at_mut(span_count);
    let (mut open, mut leftover) = lists.split_at_mut(span_count);
    let next = dirty(&mut workspace.level_next, last_level + 1);
    next.copy_from_slice(&starts[1..]);
    for i in 1..span_count {
        if areas[i] != NULL_AREA && labels[i] == 0 {
            let next = &mut next[level_of(i)];
            sorted[*next as usize] = i as u32;
            *next += 1;
        }
    }

    let stack = dirty(&mut workspace.stack, span_count);
    let mut watershed = Watershed { areas, distances, neighbours, labels, changes: &mut workspace.changes, stack };
    let mut leftover_length = 0;
    for level in (0..=first_level).rev() {
        let of_level = &sorted[starts[level as usize + 1] as usize..starts[level as usize] as usize];
        let count = watershed.add_unlabeled(open, 0, of_level);
        let mut length = watershed.add_unlabeled(open, count, &leftover[..leftover_length]);
        if (first_level - level) % SORT_INTERVAL == 0 && length > count {
            open[..length].sort_unstable();
        }

        // Grow the existing regions before starting new ones.
        length = watershed.expand_regions(if level > 0 { EXPAND_ITERATIONS } else { usize::MAX }, open, length);
        let Some(region) = watershed.start_regions(&open[..length], level as u32 * 2, next_region) else {
            ctx.error("Region ID overflow");
            return Err(BuildError::RegionIdOverflow);
        };
        next_region = region;
        std::mem::swap(&mut open, &mut leftover);
        leftover_length = length;
    }

    // Expand until every span that can be reached has a region.
    let labels = &*watershed.labels;
    let mut length = 0;
    for i in 1..span_count {
        if region_of(labels[i]) == 0 && areas[i] != NULL_AREA {
            open[length] = i as u32;
            length += 1;
        }
    }
    watershed.expand_regions(usize::MAX, open, length);

    for (region, &label) in regions.iter_mut().zip(watershed.labels.iter()).skip(1) {
        *region = region_of(label);
    }
    chf.max_regions = next_region;
    merge_and_filter_regions(ctx, min_region_area, merge_region_area, chf);
    Ok(())
}

/// Assigns the outermost `border_size` cells on each side to a region each. Returns the next region id.
fn paint_borders(
    width: usize,
    height: usize,
    border_size: usize,
    cells: &[u32],
    areas: &[u8],
    mut set: impl FnMut(usize, u16),
) -> u16 {
    if border_size == 0 {
        return 1;
    }
    let mut paint = |xs: std::ops::Range<usize>, zs: std::ops::Range<usize>, region: u16| {
        for z in zs {
            let first = cells[xs.start + z * width] as usize;
            let end = cells[xs.end + z * width] as usize;
            for (i, &area) in (first..end).zip(&areas[first..end]) {
                if area != NULL_AREA {
                    set(i, region | BORDER_REG);
                }
            }
        }
    };
    let size_x = width.min(border_size);
    let size_z = height.min(border_size);
    paint(0..size_x, 0..height, 1);
    paint(width - size_x..width, 0..height, 2);
    paint(0..width, 0..size_z, 3);
    paint(0..width, height - size_z..height, 4);
    5
}

struct Watershed<'a> {
    areas: &'a [u8],
    distances: &'a [u16],
    neighbours: &'a [[u32; 4]],
    labels: &'a mut [u32],
    /// pairs of a span and its new label
    changes: &'a mut Vec<[u32; 2]>,
    stack: &'a mut [u32],
}

impl Watershed<'_> {
    /// Appends the spans of `source` that have no label to the `length` ones in `target`. Returns the new length.
    fn add_unlabeled(&self, target: &mut [u32], mut length: usize, source: &[u32]) -> usize {
        for &i in source {
            if self.labels[i as usize] == 0 {
                target[length] = i;
                length += 1;
            }
        }
        length
    }

    /// Starts a region at every span of a list that still has no label. Returns the next region id, or `None` when
    /// there are too many.
    fn start_regions(&mut self, open: &[u32], level: u32, mut next_region: u16) -> Option<u16> {
        for &i in open {
            if self.labels[i as usize] != 0 || !self.flood_region(i, level, next_region) {
                continue;
            }
            if next_region == 0xffff {
                return None;
            }
            next_region += 1;
        }
        Some(next_region)
    }

    /// Fills a new region from `start`, over connected spans that are at most 2 levels lower. Returns false when it
    /// only contains spans that touch another region.
    fn flood_region(&mut self, start: u32, level: u32, region: u16) -> bool {
        let area = self.areas[start as usize];
        let min_distance = level.saturating_sub(2);
        let mut count = 0;
        let mut top = 0;
        self.labels[start as usize] = region as u32;
        self.stack[top] = start;
        top += 1;
        while top > 0 {
            top -= 1;
            let i = self.stack[top] as usize;
            if self.touches_other_region(i, area, region) {
                self.labels[i] = 0;
                continue;
            }
            count += 1;
            for n in self.neighbours[i] {
                let index = n as usize;
                if self.areas[index] != area
                    || (self.distances[index] as u32) < min_distance
                    || region_of(self.labels[index]) != 0
                {
                    continue;
                }
                self.labels[index] = region as u32;
                self.stack[top] = n;
                top += 1;
            }
        }
        count > 0
    }

    #[inline(always)]
    fn touches_other_region(&self, i: usize, area: u8, region: u16) -> bool {
        for dir in 0..4 {
            let a = self.neighbours[i][dir] as usize;
            if self.areas[a] != area {
                continue;
            }
            let r = region_of(self.labels[a]);
            if r & BORDER_REG != 0 {
                continue;
            }
            if r != 0 && r != region {
                return true;
            }
            let b = self.neighbours[a][(dir + 1) & 3] as usize;
            if self.areas[b] != area {
                continue;
            }
            let diagonal = region_of(self.labels[b]);
            if diagonal != 0 && diagonal != region {
                return true;
            }
        }
        false
    }

    /// Grows regions into the first `length` spans of a list, one ring per iteration. Removes the spans that got a
    /// region from the list, and returns its new length.
    fn expand_regions(&mut self, max_iterations: usize, open: &mut [u32], mut length: usize) -> usize {
        for _ in 0..max_iterations {
            if length == 0 {
                break;
            }
            length = self.find_ring(&mut open[..length]);
            if self.changes.is_empty() {
                break;
            }
            // Applied afterwards, so that the result doesn't depend on the order of the spans.
            for &[i, label] in self.changes.iter() {
                self.labels[i as usize] = label;
            }
        }
        length
    }

    /// Moves the spans next to a region from a list to `changes`. Returns the new length of the list.
    fn find_ring(&mut self, open: &mut [u32]) -> usize {
        self.changes.clear();
        let mut kept = 0;
        for k in 0..open.len() {
            let i = open[k];
            let area = self.areas[i as usize];
            let mut region = 0;
            let mut distance = 0xffff;
            for n in self.neighbours[i as usize] {
                let label = self.labels[n as usize];
                let r = region_of(label);
                if r == 0 || r & BORDER_REG != 0 || self.areas[n as usize] != area {
                    continue;
                }
                let d = (label >> DISTANCE_SHIFT) + 2;
                if d < distance {
                    region = r as u32;
                    distance = d;
                }
            }
            if region == 0 {
                open[kept] = i;
                kept += 1;
            } else {
                self.changes.push([i, region | distance << DISTANCE_SHIFT]);
            }
        }
        kept
    }
}

#[derive(Clone, Default)]
struct Region {
    span_count: usize,
    id: u16,
    area: u8,
    visited: bool,
    overlap: bool,
    connects_to_border: bool,
    /// neighbouring regions, in order around the contour
    connections: Vec<u16>,
    /// regions above or below this one
    floors: Vec<u16>,
}

impl Region {
    fn add_floor(&mut self, region: u16) {
        if !self.floors.contains(&region) {
            self.floors.push(region);
        }
    }

    fn is_mergeable(&self) -> bool {
        self.id != 0 && self.id & BORDER_REG == 0 && !self.overlap
    }

    fn can_merge_with(&self, other: &Region) -> bool {
        self.area == other.area
            && self.connections.iter().filter(|&&c| c == other.id).count() <= 1
            && !self.floors.contains(&other.id)
    }

    fn replace_neighbour(&mut self, old: u16, new: u16) {
        let mut changed = false;
        for connection in &mut self.connections {
            if *connection == old {
                *connection = new;
                changed = true;
            }
        }
        for floor in &mut self.floors {
            if *floor == old {
                *floor = new;
            }
        }
        if changed {
            remove_adjacent_duplicates(&mut self.connections, 1);
        }
    }
}

fn create_regions(count: usize) -> Vec<Region> {
    (0..count).map(|i| Region { id: i as u16, ..Region::default() }).collect()
}

/// Removes entries equal to the next one, treating the list as a loop, until `min_len` entries are left.
fn remove_adjacent_duplicates(list: &mut Vec<u16>, min_len: usize) {
    let mut i = 0;
    while i < list.len() && list.len() > min_len {
        if list[i] == list[(i + 1) % list.len()] {
            list.remove(i);
        } else {
            i += 1;
        }
    }
}

/// Moves the neighbours, floors and spans of `other` into `region`.
fn merge_regions(regions: &mut [Region], target: usize, source: usize) -> bool {
    let (target_id, source_id) = (regions[target].id, regions[source].id);
    let Some(a) = regions[target].connections.iter().position(|&c| c == source_id) else {
        return false;
    };
    let Some(b) = regions[source].connections.iter().position(|&c| c == target_id) else {
        return false;
    };

    let source_connections = std::mem::take(&mut regions[source].connections);
    let source_span_count = std::mem::take(&mut regions[source].span_count);
    let source_floors = regions[source].floors.clone();

    // Join the two contours where they touch.
    let region = &mut regions[target];
    let after = |list: &[u16], at: usize| -> Vec<u16> { list[at + 1..].iter().chain(&list[..at]).copied().collect() };
    let mut connections = after(&region.connections, a);
    connections.extend(after(&source_connections, b));
    remove_adjacent_duplicates(&mut connections, 1);
    region.connections = connections;

    for floor in source_floors {
        region.add_floor(floor);
    }
    region.span_count += source_span_count;
    true
}

fn merge_and_filter_regions(
    ctx: &mut BuildContext,
    min_region_area: usize,
    merge_region_size: usize,
    chf: &mut CompactHeightfield,
) {
    let count = chf.max_regions as usize + 1;
    let mut regions = create_regions(count);
    find_connections(ctx, chf, &mut regions);

    // Remove groups of connected regions that are too small.
    let mut stack = Vec::new();
    let mut trace = Vec::new();
    for i in 1..count {
        if regions[i].id & BORDER_REG != 0 || regions[i].span_count == 0 || regions[i].visited {
            continue;
        }
        let mut connects_to_border = false;
        let mut span_count = 0;
        trace.clear();
        regions[i].visited = true;
        stack.push(i);

        while let Some(r) = stack.pop() {
            span_count += regions[r].span_count;
            trace.push(r);
            for c in 0..regions[r].connections.len() {
                let connection = regions[r].connections[c];
                if connection & BORDER_REG != 0 {
                    connects_to_border = true;
                    continue;
                }
                let neighbour = &mut regions[connection as usize];
                if neighbour.visited || neighbour.id == 0 || neighbour.id & BORDER_REG != 0 {
                    continue;
                }
                neighbour.visited = true;
                stack.push(connection as usize);
            }
        }

        if span_count < min_region_area && !connects_to_border {
            for &r in &trace {
                regions[r].span_count = 0;
                regions[r].id = 0;
            }
        }
    }

    // Which regions have been merged into a region, and which ones have it as a neighbour or floor. A merge only has to
    // update those.
    let mut members: Vec<Vec<u16>> = (0..count).map(|i| vec![i as u16]).collect();
    let mut referrers: Vec<Vec<u16>> = vec![Vec::new(); count];
    let add_referrer = |referrers: &mut [Vec<u16>], id: u16, region: usize| {
        if let Some(list) = referrers.get_mut(id as usize)
            && list.last() != Some(&(region as u16))
        {
            list.push(region as u16);
        }
    };
    for (i, region) in regions.iter().enumerate() {
        for &id in region.connections.iter().chain(&region.floors) {
            add_referrer(&mut referrers, id, i);
        }
    }

    // Merge small regions into their neighbours.
    loop {
        let mut merged = false;
        for i in 0..count {
            let region = &regions[i];
            if !region.is_mergeable() || region.span_count == 0 {
                continue;
            }
            if region.span_count > merge_region_size && region.connections.contains(&0) {
                continue;
            }

            // Find the smallest neighbour that can be merged with.
            let mut smallest = 0xfffffff;
            let mut merge_id = region.id;
            for &connection in &region.connections {
                if connection & BORDER_REG != 0 {
                    continue;
                }
                let neighbour = &regions[connection as usize];
                if neighbour.is_mergeable()
                    && neighbour.span_count < smallest
                    && region.can_merge_with(neighbour)
                    && neighbour.can_merge_with(region)
                {
                    smallest = neighbour.span_count;
                    merge_id = neighbour.id;
                }
            }

            let old_id = region.id;
            if merge_id != old_id && merge_regions(&mut regions, merge_id as usize, i) {
                let target = merge_id as usize;
                // The target got the neighbours and floors of the other region.
                for &id in &regions[target].connections {
                    add_referrer(&mut referrers, id, target);
                }
                for &id in &regions[target].floors {
                    add_referrer(&mut referrers, id, target);
                }

                for member in std::mem::take(&mut members[old_id as usize]) {
                    regions[member as usize].id = merge_id;
                    members[target].push(member);
                }
                for referrer in std::mem::take(&mut referrers[old_id as usize]) {
                    let region = &mut regions[referrer as usize];
                    if region.id != 0 && region.id & BORDER_REG == 0 {
                        region.replace_neighbour(old_id, merge_id);
                    }
                    add_referrer(&mut referrers, merge_id, referrer as usize);
                }
                merged = true;
            }
        }
        if !merged {
            break;
        }
    }

    compress_region_ids(&mut regions, chf);
}

/// How many region ids there are. The numbers per region have space for all of them, so that looking up the region of
/// a span needs no check.
const REGION_IDS: usize = 0x10000;

fn per_region<T: Clone + Default>(buffer: &mut Vec<T>) -> &mut [T; REGION_IDS] {
    dirty(buffer, REGION_IDS).try_into().expect("a number per region")
}

/// Clears the span counts of the first `count` regions, and of the border regions, which are counted as well.
fn clear_counts(counts: &mut [u32; REGION_IDS], count: usize) {
    counts[..count].fill(0);
    counts[BORDER_REG as usize..][..5].fill(0);
}

/// Finds the size, the neighbours and the floors of each region.
fn find_connections(ctx: &mut BuildContext, chf: &mut CompactHeightfield, regions: &mut [Region]) {
    let CompactHeightfield { width, height, cells, regions: ids, areas, neighbours, workspace, .. } = chf;
    let (ids, neighbours) = (&ids[..], &neighbours[..]);
    let count = regions.len();
    let counts = per_region(&mut workspace.region_counts);
    let starts = per_region(&mut workspace.region_starts);
    clear_counts(counts, count);
    starts[..count].fill(0);
    // Spans without a region have no outline.
    starts[0] = 1;

    // Count the spans of each region, and find a span and a direction where each region ends: 1 plus 4 times the span
    // plus the direction.
    //
    // Spans next to each other are mostly of the same region. Their number is kept here and added to the count of the
    // region when another one starts, so that a span doesn't wait for the count that the one before it wrote.
    let (mut counted, mut same) = (0, 0);
    for (i, (&id, span)) in ids.iter().zip(neighbours).enumerate().skip(1) {
        let id = id as usize;
        if id != counted {
            counts[counted] += same;
            counted = id;
            same = 0;
        }
        same += 1;
        if starts[id] != 0 {
            continue;
        }
        if let Some(dir) = span.iter().position(|&n| ids[n as usize] as usize != id) {
            starts[id] = ((i << 2) | dir) as u32 + 1;
        }
    }
    counts[counted] += same;
    let stacks = dirty(&mut workspace.queue, ids.len());
    let mut stack_count = 0;
    for z in 0..*height {
        stack_count = find_stacks(cells, z * *width..(z + 1) * *width, ids, stacks, stack_count);
    }

    for (id, region) in regions.iter_mut().enumerate().skip(1) {
        region.span_count = counts[id] as usize;
        let Some(start) = starts[id].checked_sub(1).filter(|_| region.span_count > 0) else { continue };
        let (start, dir) = ((start >> 2) as usize, (start & 3) as usize);
        region.area = areas[start];
        walk_contour(ctx, start, dir, ids, neighbours, &mut region.connections);
    }

    // The regions above and below each other, where a cell has several spans.
    for &cell in &stacks[..stack_count] {
        let spans = cells[cell as usize] as usize..cells[cell as usize + 1] as usize;
        for i in spans.clone() {
            let id = ids[i];
            if id == 0 || id as usize >= count {
                continue;
            }
            let region = &mut regions[id as usize];
            for j in spans.clone() {
                let floor = ids[j];
                if i == j || floor == 0 || floor as usize >= count {
                    continue;
                }
                if floor == id {
                    region.overlap = true;
                }
                region.add_floor(floor);
            }
        }
    }
}

/// Appends the cells of a row that have more than one span to the `count` ones in `stacks`. Returns the new count.
fn find_stacks(cells: &[u32], row: std::ops::Range<usize>, ids: &[u16], stacks: &mut [u32], mut count: usize) -> usize {
    // Cells next to each other mostly have the same two regions, and adding those again would change nothing.
    let mut last = None;
    for (cell, spans) in row.clone().zip(cells[row.start..=row.end].windows(2)) {
        let (first, end) = (spans[0] as usize, spans[1] as usize);
        if end - first < 2 {
            continue;
        }
        let pair = (end - first == 2).then(|| (ids[first], ids[first + 1]));
        if pair.is_some() && pair == last {
            continue;
        }
        last = pair;
        stacks[count] = cell as u32;
        count += 1;
    }
    count
}

/// Renumbers the regions without gaps, and gives the spans the new ids.
fn compress_region_ids(regions: &mut [Region], chf: &mut CompactHeightfield) {
    let mut new_ids = vec![0u16; regions.len()];
    let mut last = 0;
    for region in regions.iter_mut() {
        if region.id == 0 || region.id & BORDER_REG != 0 {
            continue;
        }
        let new_id = &mut new_ids[region.id as usize];
        if *new_id == 0 {
            last += 1;
            *new_id = last;
        }
        region.id = *new_id;
    }
    chf.max_regions = last;

    let region_ids = per_region(&mut chf.workspace.region_ids);
    for (id, region) in region_ids.iter_mut().zip(regions.iter()) {
        *id = region.id;
    }
    for region in &mut chf.regions[1..] {
        if *region & BORDER_REG == 0 {
            *region = region_ids[*region as usize];
        }
    }
}

/// Collects the regions around the contour that starts at span `start`.
fn walk_contour(
    ctx: &mut BuildContext,
    start: usize,
    start_dir: usize,
    regions: &[u16],
    neighbours: &[[u32; 4]],
    contour: &mut Vec<u16>,
) {
    let mut across = regions[neighbours[start][start_dir] as usize];
    contour.push(across);

    let mut i = start;
    let mut dir = start_dir;
    let mut cycle = CycleDetector::new();
    for _ in 1..40000 {
        let n = neighbours[i][dir];
        let region = regions[n as usize];
        if region != regions[i] {
            if region != across {
                across = region;
                contour.push(region);
                cycle = CycleDetector::new();
            }
            dir = (dir + 1) & 3; // rotate clockwise
        } else {
            if n == NOT_CONNECTED {
                ctx.warn("walk_contour: encountered unexpected disconnected neighbour");
                return;
            }
            i = n as usize;
            dir = (dir + 3) & 3; // rotate counter-clockwise
        }
        // Where floors overlap, the walk can miss the start and go around in circles.
        if i == start && dir == start_dir || cycle.is_repeated(i, dir) {
            break;
        }
    }

    if contour.len() > 1 {
        remove_adjacent_duplicates(contour, 0);
    }
}

/// Marks a run of spans that has several regions above it.
const SEVERAL: u32 = 0xffff;

/// Assigns regions row by row: each run of connected spans continues the region above it when that is the only one,
/// and the region has no other run below it.
fn sweep_rows(ctx: &mut BuildContext, chf: &mut CompactHeightfield, border_size: usize) -> Result<(), BuildError> {
    chf.border_size = border_size;
    let CompactHeightfield { width, height, cells, areas, neighbours, regions, workspace, .. } = chf;
    let (w, h) = (*width, *height);
    regions.fill(0);
    let mut next_region = paint_borders(w, h, border_size, cells, areas, |i, region| regions[i] = region);

    // For each run of a row the region above it, and how many of its spans touch that. The first run has number 1.
    let region_above = dirty(&mut workspace.queue, regions.len());
    let sample_counts = dirty(&mut workspace.stack, regions.len());
    let samples_below = per_region(&mut workspace.region_counts);
    // No run has number 0. This is what spans without a run get.
    if let Some(none) = sample_counts.first_mut() {
        *none = 0;
    }
    // The region of a neighbour that a span can continue.
    let same = |region: u16, n: u32, area: u8| {
        if areas[n as usize] == area && region & BORDER_REG == 0 { region } else { 0 }
    };

    if w > border_size * 2 {
        for z in border_size..h.saturating_sub(border_size) {
            let row = cells[border_size + z * w] as usize..cells[w - border_size + z * w] as usize;
            samples_below[..next_region as usize].fill(0);

            // Number the runs of connected spans in the row, and store the numbers as their regions.
            let mut runs = 1;
            // The last span that got a run, which is mostly the one to the left. Its run is then not read from memory
            // right after it was written.
            let (mut last, mut last_run) = (usize::MAX, 0);
            for i in row.clone() {
                let area = areas[i];
                if area == NULL_AREA {
                    continue;
                }
                let [left, _, _, down] = neighbours[i];
                let region_left = if left as usize == last { last_run } else { regions[left as usize] };
                let mut run = same(region_left, left, area) as usize;
                if run == 0 {
                    run = runs;
                    runs += 1;
                    region_above[run] = 0;
                    sample_counts[run] = 0;
                }

                let region = same(regions[down as usize], down, area) as u32;
                if region != 0 {
                    if region_above[run] == 0 || region_above[run] == region {
                        region_above[run] = region;
                        sample_counts[run] += 1;
                        samples_below[region as usize] += 1;
                    } else {
                        region_above[run] = SEVERAL;
                    }
                }
                regions[i] = run as u16;
                (last, last_run) = (i, run as u16);
            }

            // Give each run the region above it when that is the only one and it has no other run below it, and a new
            // region otherwise. They replace the sample counts.
            for run in 1..runs {
                let region = region_above[run];
                if region != SEVERAL && region != 0 && samples_below[region as usize] == sample_counts[run] {
                    sample_counts[run] = region;
                } else {
                    if next_region == 0xffff {
                        ctx.error("Region ID overflow");
                        return Err(BuildError::RegionIdOverflow);
                    }
                    sample_counts[run] = next_region as u32;
                    next_region += 1;
                }
            }

            // Spans without a run have 0, which stays 0.
            for region in &mut regions[row] {
                if (*region as usize) < runs {
                    *region = sample_counts[*region as usize] as u16;
                }
            }
        }
    }

    chf.max_regions = next_region;
    Ok(())
}

/// Partitions the walkable space into regions with monotone partitioning. Faster than [`build_regions`] and never
/// creates overlapping regions, but the regions can be long and thin.
pub fn build_regions_monotone(
    ctx: &mut BuildContext,
    chf: &mut CompactHeightfield,
    border_size: usize,
    min_region_area: usize,
    merge_region_area: usize,
) -> Result<(), BuildError> {
    sweep_rows(ctx, chf, border_size)?;
    merge_and_filter_regions(ctx, min_region_area, merge_region_area, chf);
    Ok(())
}

/// Partitions the walkable space into layers of non-overlapping regions.
pub fn build_layer_regions(
    ctx: &mut BuildContext,
    chf: &mut CompactHeightfield,
    border_size: usize,
    min_region_area: usize,
) -> Result<(), BuildError> {
    sweep_rows(ctx, chf, border_size)?;
    merge_and_filter_layer_regions(min_region_area, chf);
    Ok(())
}

fn merge_and_filter_layer_regions(min_region_area: usize, chf: &mut CompactHeightfield) {
    let count = chf.max_regions as usize + 1;
    let mut regions = vec![Region::default(); count];
    find_layer_connections(chf, &mut regions);

    // Merge regions into layers, breadth first, as long as they don't overlap the rest of the layer.
    let mut layer_id = 1;
    let mut queue = std::collections::VecDeque::new();
    for root in 1..count {
        if regions[root].id != 0 {
            continue;
        }
        regions[root].id = layer_id;
        queue.push_back(root);

        while let Some(r) = queue.pop_front() {
            for c in 0..regions[r].connections.len() {
                let n = regions[r].connections[c];
                let neighbour = &regions[n as usize];
                if neighbour.id != 0 || neighbour.area != regions[r].area || regions[root].floors.contains(&n) {
                    continue;
                }
                queue.push_back(n as usize);

                let neighbour = &mut regions[n as usize];
                neighbour.id = layer_id;
                let span_count = std::mem::take(&mut neighbour.span_count);
                let connects_to_border = neighbour.connects_to_border;
                let floors = neighbour.floors.clone();

                let layer = &mut regions[root];
                for floor in floors {
                    layer.add_floor(floor);
                }
                layer.span_count += span_count;
                layer.connects_to_border |= connects_to_border;
            }
        }
        layer_id += 1;
    }

    // Remove small layers.
    let mut removed = vec![false; layer_id as usize];
    for region in &regions {
        if region.span_count > 0 && region.span_count < min_region_area && !region.connects_to_border {
            removed[region.id as usize] = true;
        }
    }
    for region in &mut regions {
        if removed[region.id as usize] {
            region.id = 0;
        }
    }

    compress_region_ids(&mut regions, chf);
}

/// Finds the size, the neighbours and the floors of each region.
fn find_layer_connections(chf: &mut CompactHeightfield, regions: &mut [Region]) {
    let CompactHeightfield { width, height, cells, regions: ids, areas, neighbours, workspace, .. } = chf;
    let (ids, neighbours) = (&ids[..], &neighbours[..]);
    let count = regions.len();
    let counts = per_region(&mut workspace.region_counts);
    let last_spans = per_region(&mut workspace.region_starts);
    clear_counts(counts, count);

    // Count the spans of each region and find the last span of each, and the spans that have another region next to
    // them.
    let (edges, stacks) = dirty(&mut workspace.queue, ids.len() * 2).split_at_mut(ids.len());
    let mut edge_count = 0;
    for (i, (&id, span)) in ids.iter().zip(neighbours).enumerate().skip(1) {
        counts[id as usize] += 1;
        last_spans[id as usize] = i as u32;
        let is_edge = span.iter().fold(false, |any, &n| {
            let other = ids[n as usize];
            any | ((other != id) & (other != 0))
        });
        if is_edge {
            edges[edge_count] = i as u32;
            edge_count += 1;
        }
    }
    let mut stack_count = 0;
    for z in 0..*height {
        stack_count = find_stacks(cells, z * *width..(z + 1) * *width, ids, stacks, stack_count);
    }
    for (id, region) in regions.iter_mut().enumerate().skip(1) {
        region.span_count = counts[id] as usize;
        if region.span_count > 0 {
            region.area = areas[last_spans[id] as usize];
        }
    }

    for &i in &edges[..edge_count] {
        let id = ids[i as usize];
        if id == 0 || id as usize >= count {
            continue;
        }
        let region = &mut regions[id as usize];
        for n in neighbours[i as usize] {
            let n = ids[n as usize];
            if n == id || n == 0 {
                continue;
            }
            if (n as usize) < count && !region.connections.contains(&n) {
                region.connections.push(n);
            }
            region.connects_to_border |= n & BORDER_REG != 0;
        }
    }

    // The regions above and below each other, where a cell has several spans.
    for &cell in &stacks[..stack_count] {
        let spans = cells[cell as usize] as usize..cells[cell as usize + 1] as usize;
        for i in spans.clone() {
            let id = ids[i];
            if id == 0 || id as usize >= count {
                continue;
            }
            for &floor in &ids[i + 1..spans.end] {
                if floor == id || floor == 0 || floor as usize >= count {
                    continue;
                }
                regions[id as usize].add_floor(floor);
                regions[floor as usize].add_floor(id);
            }
        }
    }
}
