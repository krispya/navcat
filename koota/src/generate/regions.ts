import type { Columns, World } from 'koota';
import type { int } from '../shared/integers';
import { columnsOf, overTables, reserveRows, rowsOf } from '../shared/tables';
import { BORDER_REGION, NULL_AREA } from './common';
import { ROWS_PER_CALL, spreadDistancesBackwards } from './compact-heightfield';
import { logError, warn } from './logs';
import { Cell, CompactHeightfield, DistanceLevel, OpenSpan, Region, RegionCount, SpanScratch } from './traits';

/** Region ids have 16 bits. */
const MAX_REGIONS = 0x10000;

/** Computes how far each span is from the border of its area, for `buildRegions`. */
export function buildDistanceField(world: World) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { forwards, blur } = distanceLoops(world);
    // A missing neighbour is far away from everything.
    columnsOf(world, SpanScratch).value[0] = 0xffff;
    // Several rows per call. A span at the start of a row has no span to its left, so it doesn't use what the row before
    // left in `previous`.
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        forwards(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]);
    }
    spreadDistancesBackwards(world);
    let max = 0;
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        max = Math.max(max, blur(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]));
    }
    world.set(CompactHeightfield, { maxDistance: max });
}

const distanceLoops = overTables([OpenSpan, SpanScratch], ({ area: areas, neighbours, distance: target }, { value: source }) => {
    /**
     * The first pass for the distances to the edge of an area, from the first span to the last.
     *
     * A span starts with a large distance when it has a neighbour of the same area on every side, and with 0 otherwise. That
     * isn't stored first: the pass only looks at spans before the current one, which already have their distance from it. So
     * the start of each span is found here, right before it is used.
     *
     * Each span waits for the distance of the one before it, which is the slowest part. So everything else is done first. The
     * distance of the last span stays in `previous` to not read it from memory right after writing it. A span that starts with
     * 0 isn't skipped: which ones do is hard to predict, and a wrong guess costs more than the work.
     */
    function forwards(start: int, end: int) {
        let previous = 0xffff;
        for (let i = start; i < end; i++) {
            const area = areas[i];
            const left = neighbours[i << 2];
            const up = neighbours[(i << 2) + 1];
            const right = neighbours[(i << 2) + 2];
            const down = neighbours[(i << 2) + 3];
            const isConnected = +(((left - 1) | (up - 1) | (right - 1) | (down - 1)) >= 0);
            const otherAreas = (areas[left] ^ area) | (areas[up] ^ area) | (areas[right] ^ area) | (areas[down] ^ area);
            const current = -(isConnected & +(otherAreas === 0)) & 0xffff;
            const a = source[down] + 2;
            const b = source[neighbours[(left << 2) + 3]] + 3;
            const c = source[neighbours[(down << 2) + 2]] + 3;
            const rest = Math.min(Math.min(current, a), Math.min(b, c));
            const straight = (left === i - 1 ? previous : source[left]) + 2;
            previous = Math.min(straight, rest);
            source[i] = previous;
        }
    }
    /** Averages each distance with the 8 around it. Returns the largest distance before that. */
    function blur(start: int, end: int): number {
        let max = 0;
        for (let i = start; i < end; i++) {
            const center = source[i];
            max = Math.max(max, center);
            if (center <= 2) {
                target[i] = center;
                continue;
            }
            // Missing neighbours are span 0, and they count as the span itself.
            source[0] = center;
            const a = neighbours[i << 2];
            const b = neighbours[(i << 2) + 1];
            const c = neighbours[(i << 2) + 2];
            const d = neighbours[(i << 2) + 3];
            const straight = source[a] + source[b] + source[c] + source[d];
            const diagonal =
                source[neighbours[(a << 2) + 1]] +
                source[neighbours[(b << 2) + 2]] +
                source[neighbours[(c << 2) + 3]] +
                source[neighbours[d << 2]];
            target[i] = ((center + straight + diagonal + 5.5) * (1 / 9)) | 0;
        }
        return max;
    }
    return { forwards, blur };
});

const EXPAND_ITERATIONS = 8;
const MIN_LEVELS = 1024;
/** Leftover spans are sorted in between the others every time this many levels of 2 were processed. */
const SORT_INTERVAL = 8;

/**
 * While partitioning, every span has a label: the region it was assigned to in the low 16 bits, and the distance from where
 * that region started in the high ones.
 */
const REGION_MASK = 0xffff;
const DISTANCE_SHIFT = 16;

/** Partitions the walkable space into regions with watershed partitioning. */
export function buildRegions(world: World, borderSize: number, minRegionArea: number, mergeRegionArea: number) {
    const { width, height, maxDistance, spanCount } = world.get(CompactHeightfield)!;

    // Sort the spans without a region by level, which is half of their distance. The spans of a level are the ones from
    // `starts[level + 1]` to `starts[level]` at the start of `queue`, so that the highest level comes first.
    const firstLevel = ((maxDistance + 1) >> 1) - 1;
    // The first level includes the spans with the maximum distance.
    const lastLevel = Math.max(0, firstLevel);
    // There are few levels, so this makes space for more than needed.
    reserveRows(world, Math.max(MIN_LEVELS, lastLevel + 2), DistanceLevel);
    const loops = watershedLoops(world);
    const { open: cells } = columnsOf(world, Cell);
    const { label: labels, queue } = columnsOf(world, SpanScratch);
    const { start: starts, next } = columnsOf(world, DistanceLevel);
    labels.fill(0, 0, spanCount);
    let nextRegion = paintBorders(world, borderSize, labels);
    starts.fill(0, 0, lastLevel + 2);
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        loops.countLevels(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width], lastLevel);
    }
    for (let level = lastLevel; level >= 0; level--) starts[level] += starts[level + 1];
    next.set(starts.subarray(1, lastLevel + 2));
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        loops.insertByLevel(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width], lastLevel);
    }

    // The other two lists in `queue`: the spans that are being worked on, and the ones that didn't get a region before.
    const capacity = rowsOf(world, SpanScratch);
    let open = capacity;
    let leftover = capacity * 2;
    let leftoverLength = 0;
    for (let level = firstLevel; level >= 0; level--) {
        const count = loops.addUnlabeled(open, 0, starts[level + 1], starts[level]);
        let length = loops.addUnlabeled(open, count, leftover, leftover + leftoverLength);
        if ((firstLevel - level) % SORT_INTERVAL === 0 && length > count) queue.subarray(open, open + length).sort();

        // Grow the existing regions before starting new ones.
        length = loops.expandRegions(level > 0 ? EXPAND_ITERATIONS : NO_LIMIT, open, length);
        nextRegion = loops.startRegions(open, length, level * 2, nextRegion);
        if (nextRegion === TOO_MANY_REGIONS) throw overflow(world);
        [open, leftover] = [leftover, open];
        leftoverLength = length;
    }

    // Expand until every span that can be reached has a region.
    let length = 0;
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        const end = cells[Math.min(height, z + ROWS_PER_CALL) * width];
        length = loops.findWithoutRegion(cells[z * width], end, open, length);
    }
    loops.expandRegions(NO_LIMIT, open, length);

    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        loops.copyRegions(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]);
    }
    world.set(CompactHeightfield, { borderSize, maxRegions: nextRegion });
    mergeAndFilterRegions(world, minRegionArea, mergeRegionArea);
}

const NO_LIMIT = 0x7fffffff;
const TOO_MANY_REGIONS = -1;

const watershedLoops = overTables(
    [OpenSpan, SpanScratch, DistanceLevel],
    (
        { area: areas, region: regions, distance: distances, neighbours },
        { label: labels, queue, changes, stack },
        { start: levelStarts, next: levelNext },
    ) => {
        function countLevels(start: int, end: int, lastLevel: int) {
            for (let i = start; i < end; i++) {
                if (areas[i] !== NULL_AREA && labels[i] === 0) levelStarts[Math.min(lastLevel, distances[i] >> 1)]++;
            }
        }

        function insertByLevel(start: int, end: int, lastLevel: int) {
            for (let i = start; i < end; i++) {
                if (areas[i] !== NULL_AREA && labels[i] === 0) queue[levelNext[Math.min(lastLevel, distances[i] >> 1)]++] = i;
            }
        }

        /**
         * Appends the spans from `start` to `end` of `queue` that have no label to the list at `target`, which has `length` spans.
         * Returns the new length.
         */
        function addUnlabeled(target: int, length: int, start: int, end: int): number {
            for (let k = start; k < end; k++) {
                const i = queue[k];
                if (labels[i] === 0) queue[target + length++] = i;
            }
            return length;
        }

        function findWithoutRegion(start: int, end: int, target: int, length: int): number {
            for (let i = start; i < end; i++) {
                if ((labels[i] & REGION_MASK) === 0 && areas[i] !== NULL_AREA) queue[target + length++] = i;
            }
            return length;
        }

        /** Copies the low 16 bits of the labels, which are the regions. */
        function copyRegions(start: int, end: int) {
            for (let i = start; i < end; i++) regions[i] = labels[i];
        }

        /** Starts a region at every span of a list that still has no label. Returns the next region id. */
        function startRegions(open: int, length: int, level: int, nextRegion: int): number {
            for (let k = open; k < open + length; k++) {
                const i = queue[k];
                if (labels[i] !== 0 || !floodRegion(i, level, nextRegion)) continue;
                if (nextRegion === 0xffff) return TOO_MANY_REGIONS;
                nextRegion++;
            }
            return nextRegion;
        }

        /**
         * Fills a new region from `start`, over connected spans that are at most 2 levels lower. Returns false when it only
         * contains spans that touch another region.
         */
        function floodRegion(start: int, level: int, region: int): boolean {
            const area = areas[start];
            const minDistance = Math.max(0, level - 2);
            let count = 0;
            let top = 0;
            labels[start] = region;
            stack[top++] = start;
            while (top > 0) {
                const i = stack[--top];
                if (touchesOtherRegion(i, area, region)) {
                    labels[i] = 0;
                    continue;
                }
                count++;
                for (let k = i << 2; k < (i << 2) + 4; k++) {
                    const n = neighbours[k];
                    if (areas[n] !== area || distances[n] < minDistance || (labels[n] & REGION_MASK) !== 0) continue;
                    labels[n] = region;
                    stack[top++] = n;
                }
            }
            return count > 0;
        }

        function touchesOtherRegion(i: int, area: int, region: int): boolean {
            for (let dir = 0; dir < 4; dir++) {
                const a = neighbours[(i << 2) + dir];
                if (areas[a] !== area) continue;
                const r = labels[a] & REGION_MASK;
                if ((r & BORDER_REGION) !== 0) continue;
                if (r !== 0 && r !== region) return true;
                const b = neighbours[(a << 2) + ((dir + 1) & 3)];
                if (areas[b] !== area) continue;
                const diagonal = labels[b] & REGION_MASK;
                if (diagonal !== 0 && diagonal !== region) return true;
            }
            return false;
        }

        /**
         * Grows regions into the spans of a list, one ring per iteration. Removes the spans that got a region from the list, and
         * returns its new length.
         */
        function expandRegions(maxIterations: int, open: int, length: int): number {
            for (let iteration = 0; iteration < maxIterations && length > 0; iteration++) {
                const kept = findRing(open, length);
                // Each span that wasn't kept is in `changes`, followed by its label.
                const changed = (length - kept) * 2;
                length = kept;
                if (changed === 0) break;
                // Applied afterwards, so that the result doesn't depend on the order of the spans.
                for (let k = 0; k < changed; k += 2) labels[changes[k]] = changes[k + 1];
            }
            return length;
        }

        /** Moves the spans next to a region from a list to `changes`. Returns the new length of the list. */
        function findRing(open: int, length: int): number {
            let changed = 0;
            let kept = open;
            for (let k = open; k < open + length; k++) {
                const i = queue[k];
                const area = areas[i];
                let region = 0;
                let distance = 0xffff;
                for (let dir = 0; dir < 4; dir++) {
                    const n = neighbours[(i << 2) + dir];
                    const label = labels[n];
                    const r = label & REGION_MASK;
                    if (r === 0 || (r & BORDER_REGION) !== 0 || areas[n] !== area) continue;
                    const d = (label >>> DISTANCE_SHIFT) + 2;
                    if (d < distance) {
                        region = r;
                        distance = d;
                    }
                }
                if (region === 0) {
                    queue[kept++] = i;
                } else {
                    changes[changed++] = i;
                    changes[changed++] = region | (distance << DISTANCE_SHIFT);
                }
            }
            return kept - open;
        }

        return { countLevels, insertByLevel, addUnlabeled, findWithoutRegion, copyRegions, startRegions, expandRegions };
    },
);

function overflow(world: World): Error {
    const message = 'the heightfield has too many regions, use smaller tiles';
    logError(world, message);
    return new Error(message);
}

/** Assigns the outermost `borderSize` cells on each side to a region each. Returns the next region id. */
function paintBorders(world: World, borderSize: number, target: Int32Array | Uint16Array): number {
    if (borderSize === 0) return 1;
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { area: areas } = columnsOf(world, OpenSpan);
    const paint = (x0: number, x1: number, z0: number, z1: number, region: number) => {
        for (let z = z0; z < z1; z++) {
            for (let i = cells[x0 + z * width]; i < cells[x1 + z * width]; i++) {
                if (areas[i] !== NULL_AREA) target[i] = region | BORDER_REGION;
            }
        }
    };
    const sizeX = Math.min(width, borderSize);
    const sizeZ = Math.min(height, borderSize);
    paint(0, sizeX, 0, height, 1);
    paint(width - sizeX, width, 0, height, 2);
    paint(0, width, 0, sizeZ, 3);
    paint(0, width, height - sizeZ, height, 4);
    return 5;
}

type Regions = Columns<typeof Region>;

/** Forgets the regions of the last build, and starts with `count` ones. */
function resetRegions(world: World, count: number): Regions {
    reserveRows(world, count, Region);
    const regions = columnsOf(world, Region);
    const { id, connections, floors } = regions;
    for (let r = 0; r < count; r++) {
        id[r] = r;
        // Setting the length of a list to 0 is a call into V8, and it gives up the memory of the list as well. A new list is
        // cheaper.
        connections[r] = [];
        floors[r] = [];
    }
    for (const column of [regions.spanCount, regions.area, regions.isVisited, regions.overlaps, regions.touchesBorder]) {
        column.fill(0, 0, count);
    }
    return regions;
}

function addFloor(floors: number[], region: number) {
    // The lists are short, and a loop is faster than the call that `includes` is.
    for (let i = 0; i < floors.length; i++) if (floors[i] === region) return;
    floors.push(region);
}

function isMergeable({ id, overlaps }: Regions, r: number): boolean {
    return id[r] !== 0 && (id[r] & BORDER_REGION) === 0 && overlaps[r] === 0;
}

function canMergeWith({ id, area, connections, floors }: Regions, r: number, other: number): boolean {
    if (area[r] !== area[other]) return false;
    let count = 0;
    for (const connection of connections[r]) if (connection === id[other]) count++;
    return count <= 1 && !floors[r].includes(id[other]);
}

function replaceNeighbour(regions: Regions, r: number, old: number, replacement: number) {
    const connections = regions.connections[r];
    const floors = regions.floors[r];
    let hasChanged = false;
    for (let i = 0; i < connections.length; i++) {
        if (connections[i] !== old) continue;
        connections[i] = replacement;
        hasChanged = true;
    }
    for (let i = 0; i < floors.length; i++) if (floors[i] === old) floors[i] = replacement;
    if (hasChanged) removeAdjacentDuplicates(connections, 1);
}

/** Gives a region the neighbours, floors and spans of another one. Returns false when they don't touch. */
function mergeRegion({ id, spanCount, connections, floors }: Regions, r: number, other: number): boolean {
    const contour = connections[r];
    const otherContour = connections[other];
    const a = contour.indexOf(id[other]);
    const b = otherContour.indexOf(id[r]);
    if (a === -1 || b === -1) return false;
    // Join the two contours where they touch. The four parts go into one new list, without a list for each.
    const joined: number[] = [];
    for (let i = a + 1; i < contour.length; i++) joined.push(contour[i]);
    for (let i = 0; i < a; i++) joined.push(contour[i]);
    for (let i = b + 1; i < otherContour.length; i++) joined.push(otherContour[i]);
    for (let i = 0; i < b; i++) joined.push(otherContour[i]);
    removeAdjacentDuplicates(joined, 1);
    connections[r] = joined;
    for (const floor of floors[other]) addFloor(floors[r], floor);
    spanCount[r] += spanCount[other];
    spanCount[other] = 0;
    connections[other] = [];
    return true;
}

/** Removes entries equal to the next one, going around in a loop, until `minLength` entries are left. */
function removeAdjacentDuplicates(list: number[], minLength: number) {
    let i = 0;
    while (i < list.length && list.length > minLength) {
        const next = i + 1 < list.length ? i + 1 : 0;
        if (list[i] !== list[next]) {
            i++;
            continue;
        }
        // The lists are short. Moving the rest down here is faster than `splice`, which is a call and makes a list of what it
        // removed.
        for (let k = i + 1; k < list.length; k++) list[k - 1] = list[k];
        list.pop();
    }
}

function mergeAndFilterRegions(world: World, minRegionArea: number, mergeRegionArea: number) {
    const count = world.get(CompactHeightfield)!.maxRegions + 1;
    const regions = resetRegions(world, count);
    findConnections(world, regions, count);
    removeSmallRegions(regions, count, minRegionArea);
    mergeSmallRegions(regions, count, mergeRegionArea);
    compressRegionIds(world, regions, count);
}

/** Finds the size, the neighbours and the floors of each region. */
function findConnections(world: World, regions: Regions, count: number) {
    const { width, height } = world.get(CompactHeightfield)!;
    reserveRows(world, MAX_REGIONS, RegionCount);
    const { scanRegions, findStacks, walkContour, findFloors } = connectionLoops(world);
    const { open: cells } = columnsOf(world, Cell);
    const { area: areas } = columnsOf(world, OpenSpan);
    const { spans: regionCounts, start: regionStarts } = columnsOf(world, RegionCount);
    regionCounts.fill(0, 0, count);
    regionStarts.fill(0, 0, count);
    // Spans without a region have no outline.
    regionStarts[0] = 1;
    let stacks = 0;
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        scanRegions(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]);
    }
    // A row per call, because cells are only compared with the ones before them in their row.
    for (let z = 0; z < height; z++) stacks = findStacks(z * width, (z + 1) * width, 0, stacks);

    for (let id = 1; id < count; id++) {
        regions.spanCount[id] = regionCounts[id];
        if (regionCounts[id] === 0) continue;
        const start = regionStarts[id] - 1;
        regions.area[id] = areas[start >> 2];
        walkContour(start >> 2, start & 3, regions.connections[id]);
    }

    findFloors(0, stacks, count, regions.floors, regions.overlaps);
}

const connectionLoops = overTables(
    [Cell, OpenSpan, SpanScratch, RegionCount],
    (
        { open: cells },
        { region: regions, neighbours },
        { queue },
        { spans: regionCounts, start: regionStarts, newId: regionIds },
        world,
    ) => {
        /**
         * Counts the spans of each region, and finds a span and a direction where each region ends: 1 plus 4 times the span plus
         * the direction, in `RegionCount.start`.
         */
        function scanRegions(start: int, end: int) {
            // Spans next to each other mostly have the same region. Adding 1 to its count in memory for each of them would make
            // every span wait for the one before it. So the spans of a run are counted here, and added when the region changes.
            let runId = 0;
            let run = 0;
            for (let i = start; i < end; i++) {
                const id = regions[i];
                if (id !== runId) {
                    regionCounts[runId] += run;
                    runId = id;
                    run = 0;
                }
                run++;
                if (regionStarts[id] !== 0) continue;
                for (let dir = 0; dir < 4; dir++) {
                    if (regions[neighbours[(i << 2) + dir]] === id) continue;
                    regionStarts[id] = ((i << 2) | dir) + 1;
                    break;
                }
            }
            regionCounts[runId] += run;
        }

        /**
         * Appends the cells from `start` to `end` that have more than one span to the list at `target`, which has `count` cells.
         * Returns the new count.
         */
        function findStacks(start: int, end: int, target: int, count: int): number {
            // Cells next to each other mostly have the same two regions, and adding those again would change nothing.
            let last = -1;
            // A cell ends where the next one starts, so each start is read once.
            let next = cells[start];
            for (let cell = start; cell < end; cell++) {
                const first = next;
                next = cells[cell + 1];
                const spans: int = next - first;
                if (spans < 2) continue;
                const pair = spans === 2 ? regions[first] | (regions[first + 1] << 16) : -1;
                if (pair === last && pair !== -1) continue;
                last = pair;
                queue[target + count++] = cell;
            }
            return count;
        }

        /**
         * Counts the spans of each region and stores the last span of each in `RegionCount.start`. Appends the spans that have another
         * region next to them to the `count` ones at the start of `queue`. Returns the new count.
         */
        function findRegionEdges(start: int, end: int, count: int): number {
            for (let i = start; i < end; i++) {
                const id = regions[i];
                regionCounts[id]++;
                regionStarts[id] = i;
                const a = regions[neighbours[i << 2]];
                const b = regions[neighbours[(i << 2) + 1]];
                const c = regions[neighbours[(i << 2) + 2]];
                const d = regions[neighbours[(i << 2) + 3]];
                const isEdge =
                    (+(a !== id) & +(a !== 0)) |
                    (+(b !== id) & +(b !== 0)) |
                    (+(c !== id) & +(c !== 0)) |
                    (+(d !== id) & +(d !== 0));
                if (isEdge !== 0) queue[count++] = i;
            }
            return count;
        }

        /** Replaces the regions that aren't borders with the ones in `RegionCount.newId`. */
        function replaceRegions(start: int, end: int) {
            for (let i = start; i < end; i++) {
                const region = regions[i];
                if ((region & BORDER_REGION) === 0) regions[i] = regionIds[region];
            }
        }

        /** Collects the regions around the contour that starts at a span. */
        function walkContour(start: int, startDir: int, contour: number[]) {
            // The walk never leaves the region of the span it starts at.
            const own = regions[start];
            const first = (start << 2) + startDir;
            let across = regions[neighbours[first]];
            contour.push(across);

            // Where floors overlap, the walk can miss the start and go around in circles. That is found by comparing with an
            // earlier step (Brent's algorithm).
            let earlier = -1;
            let steps = 0;
            let limit = 8;
            let i = start;
            let dir = startDir;
            for (let step = 1; step < 40000; step++) {
                const n = neighbours[(i << 2) + dir];
                const region = regions[n];
                if (region !== own) {
                    if (region !== across) {
                        across = region;
                        contour.push(region);
                        earlier = -1;
                        steps = 0;
                        limit = 8;
                    }
                    dir = (dir + 1) & 3; // rotate clockwise
                } else {
                    if (n === 0) {
                        warn(world, 'walkContour: a neighbour is not connected');
                        return;
                    }
                    i = n;
                    dir = (dir + 3) & 3; // rotate counter-clockwise
                }
                const position = (i << 2) + dir;
                if (position === first || position === earlier) break;
                if (++steps === limit) {
                    earlier = position;
                    steps = 0;
                    limit *= 2;
                }
            }
            if (contour.length > 1) removeAdjacentDuplicates(contour, 0);
        }

        /**
         * Finds the regions above and below each other, in the cells from `start` to `end` of `queue`, which have several spans.
         * `floors` and `overlaps` are the columns of the regions.
         */
        function findFloors(start: int, end: int, count: int, floors: number[][], overlaps: Uint8Array) {
            for (let k = start; k < end; k++) {
                const cell = queue[k];
                const first = cells[cell];
                const last = cells[cell + 1];
                for (let i = first; i < last; i++) {
                    const id = regions[i];
                    if (id === 0 || id >= count) continue;
                    const list = floors[id];
                    for (let j = first; j < last; j++) {
                        const floor = regions[j];
                        if (i === j || floor === 0 || floor >= count) continue;
                        if (floor === id) overlaps[id] = 1;
                        addFloor(list, floor);
                    }
                }
            }
        }

        return { scanRegions, findStacks, findRegionEdges, replaceRegions, walkContour, findFloors };
    },
);

/** Removes groups of connected regions that are too small. */
function removeSmallRegions({ id, spanCount, isVisited, connections }: Regions, count: number, minRegionArea: number) {
    const stack: number[] = [];
    const group: number[] = [];
    for (let start = 0; start < count; start++) {
        if (id[start] === 0 || (id[start] & BORDER_REGION) !== 0 || spanCount[start] === 0 || isVisited[start] !== 0) continue;
        let touchesBorder = false;
        let spans = 0;
        group.length = 0;
        isVisited[start] = 1;
        stack.push(start);
        while (stack.length > 0) {
            const r = stack.pop()!;
            spans += spanCount[r];
            group.push(r);
            for (const connection of connections[r]) {
                if ((connection & BORDER_REGION) !== 0) {
                    touchesBorder = true;
                    continue;
                }
                if (isVisited[connection] !== 0 || id[connection] === 0 || (id[connection] & BORDER_REGION) !== 0) continue;
                isVisited[connection] = 1;
                stack.push(connection);
            }
        }
        if (spans >= minRegionArea || touchesBorder) continue;
        for (const r of group) {
            spanCount[r] = 0;
            id[r] = 0;
        }
    }
}

function mergeSmallRegions(regions: Regions, count: number, mergeRegionArea: number) {
    // `members` has the regions that were merged into a region, and `referrers` the ones that have it as a neighbour or floor.
    // A merge only has to update those.
    const { id, spanCount, connections, floors, members, referrers } = regions;
    const addReferrer = (to: number, region: number) => {
        if (to >= count) return;
        const list = referrers[to];
        // Reading the element before the first one of an empty list is slow in V8.
        const length = list.length;
        if (length === 0 || list[length - 1] !== region) list.push(region);
    };
    const addReferrers = (region: number) => {
        for (const other of connections[region]) addReferrer(other, region);
        for (const other of floors[region]) addReferrer(other, region);
    };
    for (let r = 0; r < count; r++) {
        members[r] = [r];
        referrers[r] = [];
    }
    for (let r = 0; r < count; r++) addReferrers(r);

    let hasMerged = true;
    while (hasMerged) {
        hasMerged = false;
        for (let r = 0; r < count; r++) {
            if (!isMergeable(regions, r) || spanCount[r] === 0) continue;
            if (spanCount[r] > mergeRegionArea && connections[r].includes(0)) continue;

            // Find the smallest neighbour that can be merged with.
            let smallest = 0xfffffff;
            let target = -1;
            for (const neighbour of connections[r]) {
                if ((neighbour & BORDER_REGION) !== 0) continue;
                if (spanCount[neighbour] >= smallest || !isMergeable(regions, neighbour)) continue;
                if (!canMergeWith(regions, r, neighbour) || !canMergeWith(regions, neighbour, r)) continue;
                smallest = spanCount[neighbour];
                target = neighbour;
            }
            const oldId = id[r];
            const newId = target !== -1 ? id[target] : oldId;
            if (newId === oldId || !mergeRegion(regions, newId, r)) continue;
            hasMerged = true;

            addReferrers(newId);
            for (const member of members[oldId]) {
                id[member] = newId;
                members[newId].push(member);
            }
            members[oldId] = [];
            const moved = referrers[oldId];
            referrers[oldId] = [];
            for (const referrer of moved) {
                if (id[referrer] !== 0 && (id[referrer] & BORDER_REGION) === 0) replaceNeighbour(regions, referrer, oldId, newId);
                addReferrer(newId, referrer);
            }
        }
    }
}

/** Renumbers the regions without gaps, and gives the spans the new ids. */
function compressRegionIds(world: World, { id }: Regions, count: number) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { spans: newIds, newId: regionIds } = columnsOf(world, RegionCount);
    newIds.fill(0, 0, count);
    let last = 0;
    for (let r = 0; r < count; r++) {
        if (id[r] === 0 || (id[r] & BORDER_REGION) !== 0) continue;
        if (newIds[id[r]] === 0) newIds[id[r]] = ++last;
        id[r] = newIds[id[r]];
    }
    world.set(CompactHeightfield, { maxRegions: last });

    for (let r = 0; r < count; r++) regionIds[r] = id[r];
    const { replaceRegions } = connectionLoops(world);
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        replaceRegions(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]);
    }
}

/** Marks a run of spans that has several regions above it. */
const SEVERAL = 0xffff;

/**
 * Assigns regions row by row: each run of connected spans continues the region above it when that is the only one, and the
 * region has no other run below it.
 */
function sweepRows(world: World, borderSize: number) {
    const { width, height, spanCount } = world.get(CompactHeightfield)!;
    reserveRows(world, MAX_REGIONS, RegionCount);
    const { sweepRow } = sweepLoops(world);
    const { open: cells } = columnsOf(world, Cell);
    const { region: regions } = columnsOf(world, OpenSpan);
    regions.fill(0, 0, spanCount);
    let nextRegion = paintBorders(world, borderSize, regions);

    if (width > borderSize * 2) {
        for (let z = borderSize; z < height - borderSize; z++) {
            nextRegion = sweepRow(cells[borderSize + z * width], cells[width - borderSize + z * width], nextRegion);
            if (nextRegion === TOO_MANY_REGIONS) throw overflow(world);
        }
    }
    world.set(CompactHeightfield, { borderSize, maxRegions: nextRegion });
}

const sweepLoops = overTables(
    [OpenSpan, SpanScratch, RegionCount],
    ({ region: regions, area: areas, neighbours }, { queue, stack }, { spans: samplesBelow }) => {
        // For each run of a row the region above it, and how many of its spans touch that. The first run has number 1.
        const regionAbove = queue;
        const sampleCounts = stack;

        /**
         * Assigns regions to the spans of a row, from `start` to `end`. Returns the next region id.
         *
         * The three passes over a row are one function, so that a row is one call.
         */
        function sweepRow(start: int, end: int, nextRegion: int): number {
            samplesBelow.fill(0, 0, nextRegion);

            // Number the runs of connected spans in the row, and store the numbers as their regions.
            let runs = 1;
            for (let i = start; i < end; i++) {
                const area = areas[i];
                if (area === NULL_AREA) continue;

                // Every value is read once, also the ones that are only needed sometimes.
                const left = neighbours[i << 2];
                const down = neighbours[(i << 2) + 3];
                const leftRegion = regions[left];
                const downRegion = regions[down];
                let run = areas[left] === area && (leftRegion & BORDER_REGION) === 0 ? leftRegion : 0;
                if (run === 0) {
                    run = runs++;
                    regionAbove[run] = 0;
                    sampleCounts[run] = 0;
                }

                const region = areas[down] === area && (downRegion & BORDER_REGION) === 0 ? downRegion : 0;
                if (region !== 0) {
                    const above = regionAbove[run];
                    if (above === 0 || above === region) {
                        regionAbove[run] = region;
                        sampleCounts[run]++;
                        samplesBelow[region]++;
                    } else {
                        regionAbove[run] = SEVERAL;
                    }
                }
                regions[i] = run;
            }

            // Give each run the region above it when that is the only one and it has no other run below it, and a new region
            // otherwise. They replace the sample counts.
            for (let run = 1; run < runs; run++) {
                const region = regionAbove[run];
                if (region !== SEVERAL && region !== 0 && samplesBelow[region] === sampleCounts[run]) {
                    sampleCounts[run] = region;
                } else {
                    if (nextRegion === 0xffff) return TOO_MANY_REGIONS;
                    sampleCounts[run] = nextRegion++;
                }
            }

            // Replace the numbers of the runs with their regions. Which spans have no run is hard to predict, so 0 stands for
            // itself here, and they are replaced like the others.
            sampleCounts[0] = 0;
            for (let i = start; i < end; i++) {
                const run = regions[i];
                if (run < runs) regions[i] = sampleCounts[run];
            }
            return nextRegion;
        }

        return { sweepRow };
    },
);

/**
 * Partitions the walkable space into regions with monotone partitioning. Faster than `buildRegions` and never creates
 * overlapping regions, but the regions can be long and thin.
 */
export function buildRegionsMonotone(world: World, borderSize: number, minRegionArea: number, mergeRegionArea: number) {
    sweepRows(world, borderSize);
    mergeAndFilterRegions(world, minRegionArea, mergeRegionArea);
}

/** Partitions the walkable space into layers of regions that don't overlap. */
export function buildLayerRegions(world: World, borderSize: number, minRegionArea: number) {
    sweepRows(world, borderSize);
    const count = world.get(CompactHeightfield)!.maxRegions + 1;
    const regions = resetRegions(world, count);
    const { id, area, spanCount, touchesBorder, connections, floors } = regions;
    id.fill(0, 0, count);
    findLayerConnections(world, regions, count);

    // Merge regions into layers, nearest first, as long as they don't overlap the rest of the layer.
    let nextLayer = 1;
    const queue: number[] = [];
    for (let layer = 1; layer < count; layer++) {
        if (id[layer] !== 0) continue;
        id[layer] = nextLayer;
        queue.length = 0;
        queue.push(layer);
        for (const region of queue) {
            for (const neighbour of connections[region]) {
                if (id[neighbour] !== 0 || area[neighbour] !== area[region] || floors[layer].includes(neighbour)) continue;
                queue.push(neighbour);
                id[neighbour] = nextLayer;
                for (const floor of floors[neighbour]) addFloor(floors[layer], floor);
                spanCount[layer] += spanCount[neighbour];
                spanCount[neighbour] = 0;
                touchesBorder[layer] |= touchesBorder[neighbour];
            }
        }
        nextLayer++;
    }

    // Remove small layers.
    const { newId: isRemoved } = columnsOf(world, RegionCount);
    isRemoved.fill(0, 0, nextLayer);
    for (let r = 0; r < count; r++) {
        if (spanCount[r] > 0 && spanCount[r] < minRegionArea && touchesBorder[r] === 0) isRemoved[id[r]] = 1;
    }
    for (let r = 0; r < count; r++) if (isRemoved[id[r]] !== 0) id[r] = 0;
    compressRegionIds(world, regions, count);
}

/** Finds the size, the neighbours and the floors of each region. */
function findLayerConnections(world: World, regions: Regions, count: number) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { findRegionEdges, findStacks } = connectionLoops(world);
    const { open: cells } = columnsOf(world, Cell);
    const { area: areas, region: ids, neighbours } = columnsOf(world, OpenSpan);
    const { queue } = columnsOf(world, SpanScratch);
    const { spans: regionCounts, start: regionStarts } = columnsOf(world, RegionCount);
    const { connections, floors, touchesBorder } = regions;
    const capacity = rowsOf(world, SpanScratch);
    regionCounts.fill(0, 0, count);
    let edges = 0;
    let stacks = 0;
    for (let z = 0; z < height; z++) {
        edges = findRegionEdges(cells[z * width], cells[(z + 1) * width], edges);
        stacks = findStacks(z * width, (z + 1) * width, capacity, stacks);
    }
    for (let id = 1; id < count; id++) {
        regions.spanCount[id] = regionCounts[id];
        if (regionCounts[id] > 0) regions.area[id] = areas[regionStarts[id]];
    }

    for (let k = 0; k < edges; k++) {
        const i = queue[k];
        const id = ids[i];
        if (id === 0 || id >= count) continue;
        for (let dir = 0; dir < 4; dir++) {
            const n = ids[neighbours[i * 4 + dir]];
            if (n === id || n === 0) continue;
            if (n < count && !connections[id].includes(n)) connections[id].push(n);
            if ((n & BORDER_REGION) !== 0) touchesBorder[id] = 1;
        }
    }

    // The regions above and below each other, where a cell has several spans.
    for (let k = capacity; k < capacity + stacks; k++) {
        const cell = queue[k];
        const end = cells[cell + 1];
        for (let i = cells[cell]; i < end; i++) {
            const id = ids[i];
            if (id === 0 || id >= count) continue;
            for (let j = i + 1; j < end; j++) {
                const floor = ids[j];
                if (floor === id || floor === 0 || floor >= count) continue;
                addFloor(floors[id], floor);
                addFloor(floors[floor], id);
            }
        }
    }
}
