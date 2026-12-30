import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { closestOnPoly, type NearestPoly } from '../nav-mesh/closest';
import type { QueryFilter } from '../nav-mesh/filter';
import { polyRow } from '../nav-mesh/nodes';
import { Areas, Links, NodeLinks, Nodes, Points, Polygons, TileNodes, TileRows, Tiles, TilesInUse } from '../nav-mesh/traits';
import { canEnter } from '../nav-mesh/traversal';
import { area2, distanceToSegmentSqr, isFiniteVec3 } from '../shared/geometry';
import type { int } from '../shared/integers';
import { MAIN_SEARCH, reserveMemory } from './memory';
import { addVisit, CLOSED, OPEN, popOpen, pushOpen, resetSearch } from './search';
import { OpenVisits, Searches, VisitSlots, Visits } from './traits';

const entered = vec3.create();
const picked = vec3.create();

/** Returns random numbers from 0 to 1. */
export type Random = () => number;

/** Picks a random point on a polygon. */
function pickPoint(world: World, out: NearestPoly, index: int, random: Random) {
    const { corners } = world.get(Polygons)!.columns;
    const { position: points } = world.get(Points)!.columns;
    const { entity: refs } = world.get(Nodes)!.columns;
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
    closestOnPoly(world, out.position, index, picked);
    out.ref = refs[index] as Entity;
}

/**
 * Picks a random point on the nav mesh.
 *
 * This first picks a tile, so points are denser in tiles with less surface. Returns `false` when the tile has no polygon
 * that passes the filter.
 */
export function findRandomPoint(out: NearestPoly, world: World, filter: QueryFilter, random: Random): boolean {
    const { surface: surfaces } = world.get(Polygons)!.columns;
    const { entity: tileEntities } = world.get(Tiles)!.columns;
    const { polys: tilePolys } = world.get(TileRows)!.columns;
    const { node: polyNodes } = world.get(TileNodes)!.columns;
    const areas = world.get(Areas)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const { includeFlags, excludeFlags, passes } = filter;
    const { count: tileCount } = world.get(TilesInUse)!;
    // Picks one of a number of items while visiting them, with a chance in proportion to their weights.
    let tiles = 0;
    let tile = -1;
    for (let i = 0; i < tileCount; i++) {
        if (tileEntities[i] === -1) continue;
        tiles++;
        if (random() * tiles <= 1) tile = i;
    }
    if (tile === -1) return false;

    let total = 0;
    let poly = -1;
    const polysEnd = tilePolys[tile * 2] + tilePolys[tile * 2 + 1];
    for (let i = tilePolys[tile * 2]; i < polysEnd; i++) {
        const node = polyNodes[i];
        if (!canEnter(world, areas, nodes, node, includeFlags, excludeFlags, passes)) continue;
        total += surfaces[node];
        if (random() * total <= surfaces[node]) poly = node;
    }
    if (poly === -1) return false;
    pickPoint(world, out, poly, random);
    return true;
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
    reserveMemory(world);
    const { corners, surface: surfaces } = world.get(Polygons)!.columns;
    const { range: ranges } = world.get(NodeLinks)!.columns;
    const { to: ends, left: lefts, right: rights } = world.get(Links)!.columns;
    const areas = world.get(Areas)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const searches = world.get(Searches)!.columns;
    const visits = world.get(Visits)!.columns;
    const open = world.get(OpenVisits)!.columns;
    const visitSlots = world.get(VisitSlots)!.columns;
    const { position: positions, total: totals, node: visitNodes, parent: parents, flags: visitFlags } = visits;
    const { visit: slots } = visitSlots;
    const { base: bases } = searches;
    const { includeFlags, excludeFlags, passes } = filter;
    const start = polyRow(world, startRef);
    if (start === -1 || !isFiniteVec3(center) || !(radius >= 0 && radius < Number.POSITIVE_INFINITY)) return false;
    if (!canEnter(world, areas, nodes, start, includeFlags, excludeFlags, passes)) return false;
    const x = center[0];
    const z = center[2];
    resetSearch(world, MAIN_SEARCH);
    pushOpen(searches, visits, open, MAIN_SEARCH, addVisit(searches, visits, visitSlots, MAIN_SEARCH, start, center, -1, 0), 0);
    const base = bases[MAIN_SEARCH];
    const radiusSqr = radius * radius;
    let total = 0;
    let poly = -1;
    for (
        let current = popOpen(searches, visits, open, MAIN_SEARCH);
        current !== -1;
        current = popOpen(searches, visits, open, MAIN_SEARCH)
    ) {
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
            if (!canEnter(world, areas, nodes, to, includeFlags, excludeFlags, passes)) continue;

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
                visit = addVisit(searches, visits, visitSlots, MAIN_SEARCH, to, entered, -1, 0);
            }
            const dx = positions[visit * 3] - positions[current * 3];
            const dy = positions[visit * 3 + 1] - positions[current * 3 + 1];
            const dz = positions[visit * 3 + 2] - positions[current * 3 + 2];
            const distance = totals[current] + Math.sqrt(dx * dx + dy * dy + dz * dz);
            if ((visitFlags[visit] & OPEN) !== 0 && distance >= totals[visit]) continue;
            parents[visit] = current;
            pushOpen(searches, visits, open, MAIN_SEARCH, visit, distance);
        }
    }
    if (poly === -1) return false;
    pickPoint(world, out, poly, random);
    return true;
}
