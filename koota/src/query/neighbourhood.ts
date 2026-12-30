import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { QueryFilter } from '../nav-mesh/filter';
import { NEI_EXTERNAL, NO_REF, nodeRow, polyRow } from '../nav-mesh/nodes';
import { Areas, Links, Neighbours, NodeLinks, Nodes, Points, Polygons } from '../nav-mesh/traits';
import { canEnter } from '../nav-mesh/traversal';
import { distanceToSegmentSqr, isFiniteVec3, polysOverlap } from '../shared/geometry';
import type { int } from '../shared/integers';
import { pushRef, type RefList, resized } from '../shared/lists';
import type { ColumnsOf } from '../shared/tables';
import { MAIN_SEARCH, reserveMemory } from './memory';
import { addVisit, resetSearch, wasVisited } from './search';
import { Openings, Searches, VisitSlots, Visits } from './traits';

/** Parts of the outline of polygons, in memory that is reused from one query to the next. */
export type WallSegments = {
    /** the start and end of every segment */
    positions: Float64Array;
    /** the node each segment leads to, or -1 for a wall */
    refs: Int32Array;
    length: number;
};

export function createWallSegments(): WallSegments {
    return { positions: new Float64Array(48), refs: new Int32Array(8), length: 0 };
}

function pushSegment(out: WallSegments, ref: number, ax: number, ay: number, az: number, bx: number, by: number, bz: number) {
    const index = out.length++;
    if (index === out.refs.length) {
        out.positions = resized(out.positions, index * 12);
        out.refs = resized(out.refs, index * 2);
    }
    const { positions } = out;
    const at = index * 6;
    positions[at] = ax;
    positions[at + 1] = ay;
    positions[at + 2] = az;
    positions[at + 3] = bx;
    positions[at + 4] = by;
    positions[at + 5] = bz;
    out.refs[index] = ref;
}

function addPart(out: WallSegments, points: Float64Array, a: number, b: number, min: number, max: number, ref: number) {
    const s = min / 255;
    const t = max / 255;
    const x = points[a];
    const y = points[a + 1];
    const z = points[a + 2];
    const dx = points[b] - x;
    const dy = points[b + 1] - y;
    const dz = points[b + 2] - z;
    pushSegment(out, ref, x + s * dx, y + s * dy, z + s * dz, x + t * dx, y + t * dy, z + t * dz);
}

/** Adds the walls around a polygon, see `getWallSegments`. */
export function addWallSegments(world: World, out: WallSegments, index: int, filter: QueryFilter, includePortals: boolean) {
    const openings = world.get(Openings)!.columns;
    const areas = world.get(Areas)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const { entity: refs } = nodes;
    const { corners: polys, neighbours: starts } = world.get(Polygons)!.columns;
    const { range: ranges } = world.get(NodeLinks)!.columns;
    const { to: ends, edge: edges } = world.get(Links)!.columns;
    const { position: points } = world.get(Points)!.columns;
    const { node: neis } = world.get(Neighbours)!.columns;
    const { min: mins, max: maxs, to: openingEnds } = openings;
    const { includeFlags, excludeFlags, passes } = filter;
    const first = polys[index * 2] * 3;
    const corners = polys[index * 2 + 1];
    const firstNei = starts[index];
    for (let i = 0; i < corners; i++) {
        const edge = i === 0 ? corners - 1 : i - 1;
        const a = first + edge * 3;
        const b = first + i * 3;
        const nei = neis[firstNei + edge];
        if (nei !== NEI_EXTERNAL) {
            const ref = nei >= 0 && canEnter(world, areas, nodes, nei, includeFlags, excludeFlags, passes) ? refs[nei] : NO_REF;
            if (ref === NO_REF || includePortals) {
                pushSegment(out, ref, points[a], points[a + 1], points[a + 2], points[b], points[b + 1], points[b + 2]);
            }
            continue;
        }

        let count = 0;
        const linksStart = ranges[index * 2];
        const linksEnd = linksStart + ranges[index * 2 + 1];
        for (let link = linksStart; link < linksEnd; link++) {
            const packed = edges[link];
            const to = ends[link];
            if ((packed & 0xff) !== edge || polys[to * 2 + 1] === 0) continue;
            if (!canEnter(world, areas, nodes, to, includeFlags, excludeFlags, passes)) continue;
            insertOpening(openings, count++, (packed >>> 16) & 0xff, packed >>> 24, to);
        }
        insertOpening(openings, count++, -1, 0, -1);
        insertOpening(openings, count++, 255, 256, -1);
        for (let j = 1; j < count; j++) {
            const before = maxs[j - 1];
            const min = mins[j];
            const to = openingEnds[j];
            if (includePortals && to !== -1) addPart(out, points, a, b, min, maxs[j], refs[to]);
            if (before !== min) addPart(out, points, a, b, before, min, NO_REF);
        }
    }
}

/** Adds a part of an edge to the `count` that are there. There has to be space for it. */
function insertOpening(openings: ColumnsOf<typeof Openings>, count: int, min: int, max: int, to: int) {
    const { min: mins, max: maxs, to: openingEnds } = openings;
    let place = 0;
    while (place < count && max > mins[place]) place++;
    // There are only a few, for which this is faster than `copyWithin`.
    for (let i = count; i > place; i--) {
        mins[i] = mins[i - 1];
        maxs[i] = maxs[i - 1];
        openingEnds[i] = openingEnds[i - 1];
    }
    mins[place] = min;
    maxs[place] = max;
    openingEnds[place] = to;
}

/**
 * Finds the polygons that a circle touches and that are connected to the start, leaving out polygons that overlap others
 * in the xz plane. Meant for small circles. Returns whether the start is valid.
 */
export function findLocalNeighbourhood(
    out: RefList,
    world: World,
    startRef: number,
    center: Vec3,
    radius: number,
    filter: QueryFilter,
): boolean {
    reserveMemory(world);
    const areas = world.get(Areas)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const searches = world.get(Searches)!.columns;
    const visits = world.get(Visits)!.columns;
    const visitSlots = world.get(VisitSlots)!.columns;
    const { entity: refs } = nodes;
    const { corners: polys } = world.get(Polygons)!.columns;
    const { range: ranges } = world.get(NodeLinks)!.columns;
    const { to: ends, left: lefts, right: rights } = world.get(Links)!.columns;
    const { position: points } = world.get(Points)!.columns;
    const { includeFlags, excludeFlags, passes } = filter;
    out.length = 0;
    const start = nodeRow(world, startRef);
    if (start === -1 || !isFiniteVec3(center) || !(radius >= 0 && radius < Number.POSITIVE_INFINITY)) return false;

    resetSearch(world, MAIN_SEARCH);
    addVisit(searches, visits, visitSlots, MAIN_SEARCH, start, center, -1, 0);
    const x = center[0];
    const z = center[2];
    const radiusSqr = radius * radius;
    // The result doubles as the queue of a breadth-first search. Until the end it has the rows of the polygons.
    pushRef(out, start);
    for (let current = 0; current < out.length; current++) {
        const index = out.refs[current];
        const linksStart = ranges[index * 2];
        const linksEnd = linksStart + ranges[index * 2 + 1];
        for (let link = linksStart; link < linksEnd; link++) {
            const to = ends[link];
            const corners = polys[to * 2 + 1];
            if (wasVisited(searches, visitSlots, MAIN_SEARCH, to) || corners === 0) continue;
            if (!canEnter(world, areas, nodes, to, includeFlags, excludeFlags, passes)) continue;
            let firstLink = linksStart;
            while (ends[firstLink] !== to) firstLink++;
            const p = firstLink * 3;
            if (distanceToSegmentSqr(x, z, lefts[p], lefts[p + 2], rights[p], rights[p + 2]) > radiusSqr) continue;
            addVisit(searches, visits, visitSlots, MAIN_SEARCH, to, center, -1, 0);

            const first = polys[to * 2] * 3;
            let overlaps = false;
            for (let i = 0; i < out.length && !overlaps; i++) {
                // Connected polygons don't overlap.
                const other = out.refs[i];
                let isConnected = false;
                for (let j = linksStart; j < linksEnd && !isConnected; j++) isConnected = ends[j] === other;
                if (isConnected) continue;
                const otherCorners = polys[other * 2 + 1];
                if (otherCorners === 0) continue;
                overlaps = polysOverlap(points, first, corners, polys[other * 2] * 3, otherCorners);
            }
            if (!overlaps) pushRef(out, to);
        }
    }
    for (let i = 0; i < out.length; i++) out.refs[i] = refs[out.refs[i]];
    return true;
}

/**
 * Finds the walls around a polygon, including edges to neighbours that don't pass the filter. With `includePortals`, also
 * the parts of its outline that lead to other polygons. Returns whether the reference is to a polygon.
 */
export function getWallSegments(
    out: WallSegments,
    world: World,
    ref: number,
    filter: QueryFilter,
    includePortals: boolean,
): boolean {
    reserveMemory(world);
    out.length = 0;
    const index = polyRow(world, ref);
    if (index === -1) return false;
    addWallSegments(world, out, index, filter, includePortals);
    return true;
}
