import type { World } from 'koota';
import type { Vec3 } from 'math';
import { NEI_EXTERNAL, NO_REF, nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { Links, Neighbours, NodeLinks, NodeRef, Openings, Points, Polygon } from '../nav-mesh/traits';
import { distanceToSegmentSqr, polysOverlap } from '../shared/geometry';
import type { int } from '../shared/integers';
import { isFiniteVec3, pushRef, type RefList, resized } from '../shared/lists';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';
import { filterLoops } from './filter-loops';
import { MAIN_SEARCH, searchLoops } from './search';

/** Parts of the outline of polygons, in memory that is reused from one query to the next. */
export type WallSegments = {
    /** the start and end of every segment */
    positions: Float64Array;
    /** what each segment leads to, or -1 for a wall */
    refs: Float64Array;
    length: number;
};

export function createWallSegments(): WallSegments {
    return { positions: new Float64Array(48), refs: new Float64Array(8), length: 0 };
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

/** Looking around a polygon, as loops over the columns of a world. */
export const neighbourhoodLoops = overTables(
    [NodeRef, Polygon, NodeLinks, Links, Points, Neighbours, Openings],
    (
        { ref: refs },
        { corners: polys, neighbours: starts },
        { range: ranges },
        { to: ends, edge: edges, left: lefts, right: rights },
        { position: points },
        { node: neis },
        { min: mins, max: maxs, to: openingEnds },
        world,
    ) => {
        const { hasNode, polyIndex } = nodeLoops(world);
        const { canEnter } = filterLoops(world);
        const { resetSearch, addVisit, wasVisited } = searchLoops(world);

        function findLocalNeighbourhood(
            out: RefList,
            startRef: number,
            center: Vec3,
            radius: number,
            filter: QueryFilter,
        ): boolean {
            const { includeFlags, excludeFlags, passes } = filter;
            out.length = 0;
            if (!hasNode(startRef) || !isFiniteVec3(center) || !(radius >= 0 && radius < Number.POSITIVE_INFINITY)) return false;

            resetSearch(MAIN_SEARCH);
            addVisit(MAIN_SEARCH, startRef >>> 1, center, -1, 0);
            const x = center[0];
            const z = center[2];
            const radiusSqr = radius * radius;
            // The result doubles as the queue of a breadth-first search.
            pushRef(out, startRef);
            for (let current = 0; current < out.length; current++) {
                const index = out.refs[current] >>> 1;
                const linksStart = ranges[index * 2];
                const linksEnd = linksStart + ranges[index * 2 + 1];
                for (let link = linksStart; link < linksEnd; link++) {
                    const to = ends[link];
                    const corners = polys[to * 2 + 1];
                    if (wasVisited(MAIN_SEARCH, to) || corners === 0 || !canEnter(to, includeFlags, excludeFlags, passes))
                        continue;
                    let firstLink = linksStart;
                    while (ends[firstLink] !== to) firstLink++;
                    const p = firstLink * 3;
                    if (distanceToSegmentSqr(x, z, lefts[p], lefts[p + 2], rights[p], rights[p + 2]) > radiusSqr) continue;
                    addVisit(MAIN_SEARCH, to, center, -1, 0);

                    const first = polys[to * 2] * 3;
                    let overlaps = false;
                    for (let i = 0; i < out.length && !overlaps; i++) {
                        // Connected polygons don't overlap.
                        const other = out.refs[i] >>> 1;
                        let isConnected = false;
                        for (let j = linksStart; j < linksEnd && !isConnected; j++) isConnected = ends[j] === other;
                        if (isConnected) continue;
                        const otherCorners = polys[other * 2 + 1];
                        if (otherCorners === 0) continue;
                        overlaps = polysOverlap(points, first, corners, polys[other * 2] * 3, otherCorners);
                    }
                    if (!overlaps) pushRef(out, refs[to]);
                }
            }
            return true;
        }

        function getWallSegments(out: WallSegments, ref: number, filter: QueryFilter, includePortals: boolean): boolean {
            out.length = 0;
            const index = polyIndex(ref);
            if (index === -1) return false;
            addWallSegments(out, index, filter, includePortals);
            return true;
        }

        /** Adds the walls around a polygon, see `getWallSegments`. */
        function addWallSegments(out: WallSegments, index: int, filter: QueryFilter, includePortals: boolean) {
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
                    const ref = nei >= 0 && canEnter(nei, includeFlags, excludeFlags, passes) ? refs[nei] : NO_REF;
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
                    if ((packed & 0xff) !== edge || polys[to * 2 + 1] === 0 || !canEnter(to, includeFlags, excludeFlags, passes))
                        continue;
                    insertOpening(count++, (packed >>> 16) & 0xff, packed >>> 24, to);
                }
                insertOpening(count++, -1, 0, -1);
                insertOpening(count++, 255, 256, -1);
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
        function insertOpening(count: int, min: int, max: int, to: int) {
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

        return { findLocalNeighbourhood, getWallSegments, addWallSegments };
    },
);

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
    return loopsOf(navMeshOf(world)).neighbourhood.findLocalNeighbourhood(out, startRef, center, radius, filter);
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
    return loopsOf(navMeshOf(world)).neighbourhood.getWallSegments(out, ref, filter, includePortals);
}
