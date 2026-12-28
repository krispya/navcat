import type { World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import {
    Links,
    NodeLinks,
    NodeRef,
    Points,
    Polygon,
    RowsInUse,
    Search,
    TILE_IN_USE,
    TileNodes,
    TileRows,
    VisitSlots,
    Visits,
} from '../nav-mesh/traits';
import { area2, distanceToSegmentSqr } from '../shared/geometry';
import type { int } from '../shared/integers';
import { isFiniteVec3 } from '../shared/lists';
import { overTables } from '../shared/tables';
import { closestLoops, type NearestPoly } from './closest';
import type { QueryFilter } from './filter';
import { filterLoops } from './filter-loops';
import { CLOSED, MAIN_SEARCH, OPEN, searchLoops } from './search';

const entered = vec3.create();
const picked = vec3.create();

/** Returns random numbers from 0 to 1. */
export type Random = () => number;

/** Picking random points, as loops over the columns of a world. */
export const randomLoops = overTables(
    [Polygon, NodeLinks, Links, Visits, VisitSlots, Search, Points, NodeRef, TileRows, TileNodes],
    (
        { corners, surface: surfaces },
        { range: ranges },
        { to: ends, left: lefts, right: rights },
        { position: positions, total: totals, node: visitNodes, parent: parents, flags: visitFlags },
        { visit: slots },
        { base: bases },
        { position: points },
        { ref: refs },
        { polys: tilePolys, nextUnused },
        { node: polyNodes },
        world,
    ) => {
        const { polyIndex } = nodeLoops(world);
        const { closestOnPoly } = closestLoops(world);
        const { canEnter } = filterLoops(world);
        const { resetSearch, addVisit, pushOpen, popOpen } = searchLoops(world);

        function findRandomPoint(out: NearestPoly, filter: QueryFilter, random: Random): boolean {
            const { includeFlags, excludeFlags, passes } = filter;
            const tileCount = world.get(RowsInUse)!.tiles;
            // Picks one of a number of items while visiting them, with a chance in proportion to their weights.
            let tiles = 0;
            let tile = -1;
            for (let i = 0; i < tileCount; i++) {
                if (nextUnused[i] !== TILE_IN_USE) continue;
                tiles++;
                if (random() * tiles <= 1) tile = i;
            }
            if (tile === -1) return false;

            let total = 0;
            let poly = -1;
            const polysEnd = tilePolys[tile * 2] + tilePolys[tile * 2 + 1];
            for (let i = tilePolys[tile * 2]; i < polysEnd; i++) {
                const node = polyNodes[i];
                if (!canEnter(node, includeFlags, excludeFlags, passes)) continue;
                total += surfaces[node];
                if (random() * total <= surfaces[node]) poly = node;
            }
            if (poly === -1) return false;
            pickPoint(out, poly, random);
            return true;
        }

        function findRandomPointAroundCircle(
            out: NearestPoly,
            startRef: number,
            center: Vec3,
            radius: number,
            filter: QueryFilter,
            random: Random,
        ): boolean {
            const { includeFlags, excludeFlags, passes } = filter;
            const start = polyIndex(startRef);
            if (start === -1 || !isFiniteVec3(center) || !(radius >= 0 && radius < Number.POSITIVE_INFINITY)) return false;
            if (!canEnter(start, includeFlags, excludeFlags, passes)) return false;
            const x = center[0];
            const z = center[2];
            resetSearch(MAIN_SEARCH);
            pushOpen(MAIN_SEARCH, addVisit(MAIN_SEARCH, start, center, -1, 0), 0);
            const base = bases[MAIN_SEARCH];
            const radiusSqr = radius * radius;
            let total = 0;
            let poly = -1;
            for (let current = popOpen(MAIN_SEARCH); current !== -1; current = popOpen(MAIN_SEARCH)) {
                const index = visitNodes[current];
                const surface = surfaces[index];
                total += surface;
                if (random() * total <= surface) poly = index;

                const parent = parents[current];
                const parentNode = parent === -1 ? -1 : visitNodes[parent];
                const linksStart = ranges[index * 2];
                const linksEnd = linksStart + ranges[index * 2 + 1];
                for (let link = linksStart; link < linksEnd; link++) {
                    const to = ends[link];
                    if (to === parentNode || corners[to * 2 + 1] === 0) continue;
                    if (!canEnter(to, includeFlags, excludeFlags, passes)) continue;

                    let visit = slots[to * 4] - base;
                    if (visit >= 0 && (visitFlags[visit] & CLOSED) !== 0) continue;
                    let first = linksStart;
                    while (ends[first] !== to) first++;
                    const p = first * 3;
                    if (distanceToSegmentSqr(x, z, lefts[p], lefts[p + 2], rights[p], rights[p + 2]) > radiusSqr) continue;
                    if (visit < 0) {
                        entered[0] = lefts[p] + 0.5 * (rights[p] - lefts[p]);
                        entered[1] = lefts[p + 1] + 0.5 * (rights[p + 1] - lefts[p + 1]);
                        entered[2] = lefts[p + 2] + 0.5 * (rights[p + 2] - lefts[p + 2]);
                        visit = addVisit(MAIN_SEARCH, to, entered, -1, 0);
                    }
                    const dx = positions[visit * 3] - positions[current * 3];
                    const dy = positions[visit * 3 + 1] - positions[current * 3 + 1];
                    const dz = positions[visit * 3 + 2] - positions[current * 3 + 2];
                    const distance = totals[current] + Math.sqrt(dx * dx + dy * dy + dz * dz);
                    if ((visitFlags[visit] & OPEN) !== 0 && distance >= totals[visit]) continue;
                    parents[visit] = current;
                    pushOpen(MAIN_SEARCH, visit, distance);
                }
            }
            if (poly === -1) return false;
            pickPoint(out, poly, random);
            return true;
        }

        /** Picks a random point on a polygon. */
        function pickPoint(out: NearestPoly, index: int, random: Random) {
            const s = random();
            const v = Math.sqrt(random());
            const first = corners[index * 2] * 3;
            const end = first + corners[index * 2 + 1] * 3;
            const x = points[first];
            const z = points[first + 2];
            let sum = 0;
            for (let c = first + 6; c < end; c += 3) {
                sum += Math.max(area2(x, z, points[c - 3], points[c - 1], points[c], points[c + 2]), 0.001);
            }

            // Pick a triangle, weighted by area.
            const threshold = s * sum;
            let before = 0;
            let u = 1;
            let triangle = end - 3;
            for (let c = first + 6; c < end; c += 3) {
                const area = area2(x, z, points[c - 3], points[c - 1], points[c], points[c + 2]);
                if (threshold >= before && threshold < before + area) {
                    u = (threshold - before) / area;
                    triangle = c;
                    break;
                }
                before += area;
            }
            const a = 1 - v;
            const b = (1 - u) * v;
            const c = u * v;
            picked[0] = a * x + b * points[triangle - 3] + c * points[triangle];
            picked[2] = a * z + b * points[triangle - 1] + c * points[triangle + 2];
            closestOnPoly(out.position, index, picked);
            out.ref = refs[index];
        }

        return { findRandomPoint, findRandomPointAroundCircle };
    },
);

/**
 * Picks a random point on the nav mesh.
 *
 * This first picks a tile, so points are denser in tiles with less surface. Returns `false` when the tile has no polygon
 * that passes the filter.
 */
export function findRandomPoint(out: NearestPoly, world: World, filter: QueryFilter, random: Random): boolean {
    return loopsOf(navMeshOf(world)).random.findRandomPoint(out, filter, random);
}

/**
 * Picks a random point on the polygons that a circle touches and that can be reached from the start. The point itself can
 * be outside of the circle. Returns `false` when the start isn't valid or doesn't pass the filter.
 */
export function findRandomPointAroundCircle(
    out: NearestPoly,
    world: World,
    startRef: number,
    center: Vec3,
    radius: number,
    filter: QueryFilter,
    random: Random,
): boolean {
    return loopsOf(navMeshOf(world)).random.findRandomPointAroundCircle(out, startRef, center, radius, filter, random);
}
