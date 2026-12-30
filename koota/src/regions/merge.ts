// Regions as a graph: what is next to, above and below each of them, to merge the small ones.

import type { World } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { CompactHeightfield, OpenCells, OpenSpans } from '../compact-heightfield/traits';
import type { int } from '../shared/integers';
import type { ColumnsOf } from '../shared/tables';
import { BORDER_REGION } from './config';
import { Partition, RegionCounts, RegionScratch, Regions, SpanRegions } from './traits';

export type RegionColumns = ColumnsOf<typeof Regions>;

/** Forgets the regions of the last build, and starts with `count` ones. */
export function resetRegions(world: World, count: number): RegionColumns {
    const regions = world.get(Regions)!;
    regions.resize(0);
    regions.resize(count);
    const { id } = regions.columns;
    for (let r = 0; r < count; r++) id[r] = r;
    return regions.columns;
}

export function addFloor(floors: number[], region: number) {
    // The lists are short, and a loop is faster than the call that `includes` is.
    for (let i = 0; i < floors.length; i++) if (floors[i] === region) return;
    floors.push(region);
}

function isMergeable({ id, overlaps }: RegionColumns, r: number): boolean {
    return id[r] !== 0 && (id[r] & BORDER_REGION) === 0 && overlaps[r] === 0;
}

function canMergeWith({ id, area, connections, floors }: RegionColumns, r: number, other: number): boolean {
    if (area[r] !== area[other]) return false;
    let count = 0;
    for (const connection of connections[r]) if (connection === id[other]) count++;
    return count <= 1 && !floors[r].includes(id[other]);
}

function replaceNeighbour(regions: RegionColumns, r: number, old: number, replacement: number) {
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
function mergeRegion({ id, spanCount, connections, floors }: RegionColumns, r: number, other: number): boolean {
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

/** Removes the small regions, or merges them with others. */
export function mergeAndFilterRegions(world: World, minRegionArea: number, mergeRegionArea: number) {
    const count = world.get(Partition)!.maxRegions + 1;
    const regions = resetRegions(world, count);
    findConnections(world, regions, count);
    removeSmallRegions(regions, count, minRegionArea);
    mergeSmallRegions(regions, count, mergeRegionArea);
    compressRegionIds(world, regions, count);
}

/** Finds the size, the neighbours and the floors of each region. */
function findConnections(world: World, regions: RegionColumns, count: number) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { first: cells } = world.get(OpenCells)!.columns;
    const { queue } = world.get(RegionScratch)!.columns;
    const {
        count: spanCount,
        columns: { area: areas, neighbours },
    } = world.get(OpenSpans)!;
    const { region: ids } = world.get(SpanRegions)!.columns;
    const { spans: regionCounts, start: regionStarts } = world.get(RegionCounts)!.columns;
    regionCounts.fill(0, 0, count);
    regionStarts.fill(0, 0, count);
    // Spans without a region have no outline.
    regionStarts[0] = 1;
    let stacks = 0;
    scanRegions(ids, neighbours, regionCounts, regionStarts, spanCount);
    // A row per call, because cells are only compared with the ones before them in their row.
    for (let z = 0; z < height; z++) stacks = findStacks(cells, ids, queue, z * width, (z + 1) * width, 0, stacks);

    for (let id = 1; id < count; id++) {
        regions.spanCount[id] = regionCounts[id];
        if (regionCounts[id] === 0) continue;
        const start = regionStarts[id] - 1;
        regions.area[id] = areas[start >> 2];
        walkContour(world, ids, neighbours, start >> 2, start & 3, regions.connections[id]);
    }

    findFloors(cells, ids, queue, stacks, count, regions.floors, regions.overlaps);
}

/**
 * Counts the spans of each region, and finds a span and a direction where each region ends: 1 plus 4 times the span plus
 * the direction, in `RegionCounts.start`.
 */
function scanRegions(regions: Uint16Array, neighbours: Int32Array, regionCounts: Int32Array, regionStarts: Int32Array, end: int) {
    // Spans next to each other mostly have the same region. Adding 1 to its count in memory for each of them would make
    // every span wait for the one before it. So the spans of a run are counted here, and added when the region changes.
    let runId = 0;
    let run = 0;
    for (let i = 1; i < end; i++) {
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
export function findStacks(
    cells: Int32Array,
    regions: Uint16Array,
    queue: Int32Array,
    start: int,
    end: int,
    target: int,
    count: int,
): number {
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

/** Collects the regions around the contour that starts at a span. */
function walkContour(world: World, regions: Uint16Array, neighbours: Int32Array, start: int, startDir: int, contour: number[]) {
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
                buildLogActions(world).warn('walkContour: a neighbour is not connected');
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
function findFloors(
    cells: Int32Array,
    regions: Uint16Array,
    queue: Int32Array,
    end: int,
    count: int,
    floors: number[][],
    overlaps: Uint8Array,
) {
    for (let k = 0; k < end; k++) {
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

/** Removes groups of connected regions that are too small. */
function removeSmallRegions({ id, spanCount, isVisited, connections }: RegionColumns, count: number, minRegionArea: number) {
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

function mergeSmallRegions(regions: RegionColumns, count: number, mergeRegionArea: number) {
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
    for (let r = 0; r < count; r++) members[r].push(r);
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
export function compressRegionIds(world: World, { id }: RegionColumns, count: number) {
    const { spans: newIds, newId: regionIds } = world.get(RegionCounts)!.columns;
    newIds.fill(0, 0, count);
    let last = 0;
    for (let r = 0; r < count; r++) {
        if (id[r] === 0 || (id[r] & BORDER_REGION) !== 0) continue;
        if (newIds[id[r]] === 0) newIds[id[r]] = ++last;
        id[r] = newIds[id[r]];
    }
    world.set(Partition, { maxRegions: last });

    for (let r = 0; r < count; r++) regionIds[r] = id[r];
    const {
        count: spanCount,
        columns: { region: regions },
    } = world.get(SpanRegions)!;
    for (let i = 1; i < spanCount; i++) {
        const region = regions[i];
        if ((region & BORDER_REGION) === 0) regions[i] = regionIds[region];
    }
}
