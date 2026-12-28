import type { World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { NO_REF, nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { Links, NodeLinks, NodeRef } from '../nav-mesh/traits';
import { copyRefs, growRefs, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import { closestLoops, createNearestPoly, type NearestPoly } from './closest';
import type { QueryFilter } from './filter';
import { createNodePath, type NodePath, nodePathLoops } from './node-path';
import {
    createStraightPath,
    POINT_END,
    POINT_OFF_MESH,
    pushPoint,
    readPoint,
    type StraightPath,
    straightLoops,
} from './straight-path';
import { surfaceLoops } from './surface';

/** A path between two positions, in memory that is reused from one query to the next. */
export type Path = StraightPath &
    NodePath & {
        /** the start on the nav mesh */
        start: NearestPoly;
        /** the end on the nav mesh */
        end: NearestPoly;
    };

export function createPath(): Path {
    return { ...createStraightPath(), ...createNodePath(), start: createNearestPoly(), end: createNearestPoly() };
}

/** Why there is no path. */
export type PathError = 'start-not-found' | 'end-not-found' | 'path-not-found';

const NO_LIMIT = 0x7fffffff;

export type SmoothPathOptions = {
    /** the distance between points */
    stepSize: number;
    /** how close to get to corners */
    slop: number;
    maxPoints: number;
    /** see `findNodePath` */
    raycastDistance?: number;
};

const MAX_CORRIDOR = 256;
const position = vec3.create();
const corner = vec3.create();
const step = vec3.create();
const connectionStart = vec3.create();

/** Whether two positions are close on the xz plane, and not too far apart in height. */
function isInRange(a: Vec3, b: Vec3, radius: number, height: number): boolean {
    const dx = b[0] - a[0];
    const dz = b[2] - a[2];
    return dx * dx + dz * dz < radius * radius && Math.abs(b[1] - a[1]) < height;
}

/** Removes references from the start of a list. */
export function removeFirst(path: RefList, count: number) {
    path.refs.copyWithin(0, count, path.length);
    path.length -= count;
}

/** Updates the start of a path after moving through the `visited` nodes. */
export function mergeCorridorStart(path: RefList, visited: RefList, maxNodes: number) {
    // Mostly the first node is the only one that was visited.
    if (visited.length === 1 && path.length > 0 && path.refs[0] === visited.refs[0] && !includes(path, visited.refs[0], 1)) {
        path.length = Math.min(path.length, maxNodes);
        return;
    }
    // The furthest node of the path that was visited.
    let inPath = path.length - 1;
    let inVisited = -1;
    for (; inPath >= 0; inPath--) {
        inVisited = visited.length - 1;
        while (inVisited >= 0 && visited.refs[inVisited] !== path.refs[inPath]) inVisited--;
        if (inVisited >= 0) break;
    }
    if (inPath < 0) return;

    // Replace everything up to that node with the way back to it.
    const count = visited.length - inVisited;
    const kept = path.length - inPath - 1;
    growRefs(path, count + kept);
    path.refs.copyWithin(count, inPath + 1, path.length);
    for (let i = 0; i < count; i++) path.refs[i] = visited.refs[visited.length - 1 - i];
    path.length = Math.min(count + kept, maxNodes);
}

function includes(path: RefList, ref: number, first: number): boolean {
    for (let i = first; i < path.length; i++) if (path.refs[i] === ref) return true;
    return false;
}

const MAX_LOOK_AHEAD = 6;
const MAX_NEIGHBOURS = 16;

/** Finding paths between positions, as loops over the columns of a world. */
export const pathLoops = overTables([NodeRef, NodeLinks, Links], ({ ref: nodeRefs }, { range }, { to: ends }, world) => {
    const { polyIndex } = nodeLoops(world);
    const { findNearestPoly } = closestLoops(world);
    const { findNodePath } = nodePathLoops(world);
    const { pullString, readCrossing } = straightLoops(world);
    const { slide } = surfaceLoops(world);

    function findPath(
        out: Path,
        start: Vec3,
        end: Vec3,
        halfExtents: Vec3,
        filter: QueryFilter,
        raycastDistance: number,
    ): PathError | null {
        const error = findNodes(out, start, end, halfExtents, filter, raycastDistance);
        if (error !== null) return error;
        const { refs, length } = out.nodes;
        if (!pullString(out, out.start.position, out.end.position, refs, 0, length, NO_LIMIT, 'none')) {
            return 'path-not-found';
        }
        if (out.partial) out.complete = false;
        return null;
    }

    /** Finds a path without its points. */
    function findNodes(
        out: Path,
        start: Vec3,
        end: Vec3,
        halfExtents: Vec3,
        filter: QueryFilter,
        raycastDistance: number,
    ): PathError | null {
        out.points.length = 0;
        if (!findNearestPoly(out.start, start, halfExtents, filter)) return 'start-not-found';
        if (!findNearestPoly(out.end, end, halfExtents, filter)) return 'end-not-found';
        const { ref: from, position: a } = out.start;
        const { ref: to, position: b } = out.end;
        return findNodePath(out, from, to, a, b, filter, raycastDistance) ? null : 'path-not-found';
    }

    function findSmoothPath(
        out: Path,
        start: Vec3,
        end: Vec3,
        halfExtents: Vec3,
        filter: QueryFilter,
        options: SmoothPathOptions,
    ): PathError | null {
        const { stepSize, slop, maxPoints, raycastDistance = 0 } = options;
        const error = findNodes(out, start, end, halfExtents, filter, raycastDistance);
        if (error !== null) return error;
        const { points, end: target } = out;
        const { corners: steer, visited, corridor } = navMeshOf(world).scratch;
        vec3.copy(position, out.start.position);
        copyRefs(corridor, out.nodes);
        pushPoint(points, position, out.start.ref, 0);

        while (corridor.length > 0 && points.length < maxPoints) {
            // The next corner that isn't right at the start, or the next off-mesh connection.
            if (!pullString(steer, position, target.position, corridor.refs, 0, corridor.length, 3, 'none')) break;
            const { flags, refs, length } = steer.points;
            let next = 0;
            while (next < length) {
                readPoint(corner, steer.points, next);
                if ((flags[next] & POINT_OFF_MESH) !== 0 || !isInRange(corner, position, slop, 1000)) break;
                next++;
            }
            const poly = polyIndex(corridor.refs[0]);
            if (next === length || poly === -1) break;

            const distance = vec3.distance(position, corner);
            const scale = distance > 0 ? Math.min(stepSize, distance) / distance : 0;
            vec3.subtract(step, corner, position);
            vec3.scaleAndAdd(step, position, step, scale);
            slide(position, poly, position, step, filter, visited);
            mergeCorridorStart(corridor, visited, MAX_CORRIDOR);
            cutDetour(corridor);

            if (isInRange(position, corner, slop, 1)) {
                if ((flags[next] & POINT_END) !== 0) {
                    pushPoint(points, target.position, target.ref, POINT_END);
                    break;
                }
                if ((flags[next] & POINT_OFF_MESH) !== 0) {
                    // Continue on the other side of the connection.
                    const connection = refs[next];
                    let index = 0;
                    while (index < corridor.length && corridor.refs[index] !== connection) index++;
                    const previous = corridor.refs[(index === corridor.length ? index : Math.max(1, index)) - 1];
                    removeFirst(corridor, Math.min(index + 1, corridor.length));
                    if (readCrossing(connectionStart, step, previous >>> 1, connection >>> 1) !== NO_REF) {
                        pushPoint(points, position, connection, POINT_OFF_MESH);
                        vec3.copy(position, step);
                    }
                }
            }
            if (points.length < maxPoints) pushPoint(points, position, corridor.length > 0 ? corridor.refs[0] : target.ref, 0);
        }
        return null;
    }

    /**
     * Cuts out a small detour, where a node a bit further along the path is also next to the first one. That happens when
     * moving along the edge of a tile.
     */
    function cutDetour(path: RefList) {
        if (path.length < 3) return;
        const first = path.refs[0] >>> 1;
        if (first >= nodeRefs.length) return;
        const linksStart = range[first * 2];
        const linksEnd = linksStart + Math.min(range[first * 2 + 1], MAX_NEIGHBOURS);
        for (let i = Math.min(path.length, MAX_LOOK_AHEAD) - 1; i >= 2; i--) {
            for (let link = linksStart; link < linksEnd; link++) {
                if (nodeRefs[ends[link]] !== path.refs[i]) continue;
                path.refs.copyWithin(1, i, path.length);
                path.length -= i - 1;
                return;
            }
        }
    }

    return { findPath, findSmoothPath };
});

/**
 * Finds a path between two positions, with a point at every corner. Returns `null`, or why there is no path.
 *
 * The start and end can be up to `halfExtents` away from the nav mesh. See `findNodePath` for `raycastDistance`.
 */
export function findPath(
    out: Path,
    world: World,
    start: Vec3,
    end: Vec3,
    halfExtents: Vec3,
    filter: QueryFilter,
    raycastDistance = 0,
): PathError | null {
    return loopsOf(navMeshOf(world)).path.findPath(out, start, end, halfExtents, filter, raycastDistance);
}

/**
 * Finds a path between two positions that follows the height of the surface, by moving along it in small steps. Returns
 * `null`, or why there is no path.
 */
export function findSmoothPath(
    out: Path,
    world: World,
    start: Vec3,
    end: Vec3,
    halfExtents: Vec3,
    filter: QueryFilter,
    options: SmoothPathOptions,
): PathError | null {
    return loopsOf(navMeshOf(world)).path.findSmoothPath(out, start, end, halfExtents, filter, options);
}
