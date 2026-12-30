import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { isOverPoly, surfacePoint } from '../nav-mesh/closest';
import type { QueryFilter } from '../nav-mesh/filter';
import { NO_REF, polyRow } from '../nav-mesh/nodes';
import { canEnter } from '../nav-mesh/traversal';
import { closestT, distanceToSegmentSqr, lerpPoints } from '../shared/geometry';
import type { int } from '../shared/integers';
import { createRefList, isFiniteVec3, type RefList } from '../shared/lists';
import { MAIN_SEARCH, openMemory } from './memory';
import { addVisit, CLOSED, resetSearch, traceSearch } from './search';
import type { QueryMemory } from './traits';

/** Where `moveAlongSurface` ended up. */
export type SurfaceMove = {
    position: Vec3;
    ref: Entity;
    /** the polygons between the start and the end, including both */
    visited: RefList;
};

export function createSurfaceMove(): SurfaceMove {
    return { position: vec3.create(), ref: NO_REF, visited: createRefList() };
}

/** `moveAlongSurface` for a polygon that is known to exist. Returns the polygon the position is on. */
export function slide(
    memory: QueryMemory,
    out: Vec3,
    start: int,
    from: Vec3,
    to: Vec3,
    filter: QueryFilter,
    visited: RefList,
): number {
    const { navMesh } = memory;
    const { corners: polys } = navMesh.polygons;
    const { range: ranges } = navMesh.nodeLinks;
    const { position: points } = navMesh.points;
    const { to: ends, edge: edges } = navMesh.links;
    const { node: visitNodes } = memory.visits;
    const { visit: slots } = memory.slots;
    const { base: bases } = memory.searches;
    const { entity: refs } = navMesh.nodes;
    const { includeFlags, excludeFlags, passes } = filter;
    // Most steps are small, and stay inside the polygon.
    if (isOverPoly(navMesh, start, to)) {
        visited.length = 1;
        visited.refs[0] = refs[start];
        surfacePoint(navMesh, out, start, to);
        return start;
    }

    // The search nodes double as the queue of a breadth-first search.
    resetSearch(memory, MAIN_SEARCH);
    addVisit(memory, MAIN_SEARCH, start, from, -1, CLOSED);
    const base = bases[MAIN_SEARCH];
    const endX = to[0];
    const endZ = to[2];
    const centerX = from[0] + 0.5 * (endX - from[0]);
    const centerZ = from[2] + 0.5 * (endZ - from[2]);
    const radius = vec3.distance(from, to) / 2 + 0.001;
    const radiusSqr = radius * radius;

    let best = 0;
    let min = Number.POSITIVE_INFINITY;
    let wallA = -1;
    let wallB = -1;
    let wallT = 0;
    let isInside = false;
    let count = 1;
    for (let current = 0; current < count; current++) {
        const node = visitNodes[current];
        const first = polys[node * 2] * 3;
        const corners = polys[node * 2 + 1];
        if (current > 0 && isOverPoly(navMesh, node, to)) {
            best = current;
            isInside = true;
            break;
        }

        const linksStart = ranges[node * 2];
        const linksEnd = linksStart + ranges[node * 2 + 1];
        for (let i = 0; i < corners; i++) {
            const edge = i === 0 ? corners - 1 : i - 1;
            const a = first + edge * 3;
            const b = first + i * 3;
            let isWall = true;
            /** whether the edge is near enough, once it is known */
            let isNear = -1;
            for (let link = linksStart; ; link++) {
                // Finds the next link in a loop without calls, because V8 checks the arrays again after every call.
                while (link < linksEnd && (edges[link] & 0xff) !== edge) link++;
                if (link >= linksEnd) break;
                const neighbour = ends[link];
                if (polys[neighbour * 2 + 1] === 0 || !canEnter(navMesh, neighbour, includeFlags, excludeFlags, passes)) continue;
                isWall = false;
                if (slots[neighbour * 4] >= base) continue;
                // Don't go further than needed to reach the end.
                if (isNear === -1) {
                    const distance = distanceToSegmentSqr(centerX, centerZ, points[a], points[a + 2], points[b], points[b + 2]);
                    isNear = distance <= radiusSqr ? 1 : 0;
                }
                if (isNear === 1) {
                    addVisit(memory, MAIN_SEARCH, neighbour, from, current, CLOSED);
                    count++;
                }
            }
            if (isWall) {
                const ax = points[a];
                const az = points[a + 2];
                const bx = points[b];
                const bz = points[b + 2];
                const t = closestT(endX, endZ, ax, az, bx, bz);
                const dx = ax + t * (bx - ax) - endX;
                const dz = az + t * (bz - az) - endZ;
                const distance = dx * dx + dz * dz;
                if (distance < min) {
                    min = distance;
                    best = current;
                    wallA = a;
                    wallB = b;
                    wallT = t;
                }
            }
        }
    }

    const node = visitNodes[best];
    traceSearch(memory, visited, MAIN_SEARCH, best);
    if (isInside) {
        surfacePoint(navMesh, out, node, to);
        return node;
    }
    if (wallA === -1) vec3.copy(out, from);
    else lerpPoints(out, points, wallA, wallB, wallT);
    if (isOverPoly(navMesh, node, out)) surfacePoint(navMesh, out, node, out);
    return node;
}

/** Moves towards `end`, sliding along walls. Meant for short distances. Returns whether the start and the end are valid. */
export function moveAlongSurface(
    out: SurfaceMove,
    world: World,
    startRef: number,
    start: Vec3,
    end: Vec3,
    filter: QueryFilter,
): boolean {
    const memory = openMemory(world);
    const { navMesh } = memory;
    const { entity: refs } = navMesh.nodes;
    const index = polyRow(navMesh, startRef);
    if (index === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) return false;
    out.ref = refs[slide(memory, out.position, index, start, end, filter, out.visited)] as Entity;
    return true;
}
