// What to do with the path of a `Corridor`. The functions change positions that the caller read from the trait, and writes back.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { Motion, Walking } from '../agents/traits';
import type { QueryFilter } from '../nav-mesh/filter';
import { NO_REF, nodeRow } from '../nav-mesh/nodes';
import type { NavMesh } from '../nav-mesh/traits';
import { canEnter } from '../nav-mesh/traversal';
import { queryActions } from '../query/actions';
import { mergeCorridorStart, removeFirst } from '../query/path';
import { raycast } from '../query/raycast';
import { POINT_END, POINT_OFF_MESH, pullString, readCrossing } from '../query/straight-path';
import { moveAlongSurface } from '../query/surface';
import { growRefs, pushRef, type RefList } from '../shared/lists';
import { takeQuickSearch } from './scratch';
import { Corners, Corridor, type CrowdScratch, Following } from './traits';

/** Corners closer than this are skipped. */
const MIN_CORNER_DISTANCE = 0.01;
const MAX_TOPOLOGY_ITERATIONS = 32;
const NO_LIMIT = 0x7fffffff;

const goal = vec3.create();
const from = vec3.create();

/** The polygon that the path starts in. */
export function firstOf(path: RefList): number {
    return path.length === 0 ? NO_REF : path.refs[0];
}

/** The polygon that the path ends in. */
export function lastOf(path: RefList): number {
    return path.length === 0 ? NO_REF : path.refs[path.length - 1];
}

/** Goes back to a single polygon. */
export function resetPath(path: RefList, ref: number) {
    path.length = 0;
    pushRef(path, ref);
}

/** Moves along the surface from `position` towards `to`. */
export function movePosition(world: World, { move }: CrowdScratch, path: RefList, position: Vec3, to: Vec3, filter: QueryFilter) {
    if (!moveAlongSurface(move, world, firstOf(path), position, to, filter)) return;
    mergeCorridorStart(path, move.visited, NO_LIMIT);
    vec3.copy(position, move.position);
}

/**
 * Finds the next corners on the way to the target, up to the next off-mesh connection, and puts them in `CrowdScratch`. The first
 * one is at the returned index. Returns the number of corners when there are none, or the path is broken.
 */
export function findCorners(
    navMesh: NavMesh,
    { corners }: CrowdScratch,
    path: RefList,
    position: Vec3,
    target: Vec3,
    maxCorners: number,
): number {
    const { points } = corners;
    if (!pullString(navMesh, corners, position, target, path.refs, 0, path.length, maxCorners, 'none')) {
        points.length = 0;
        return 0;
    }
    const { positions, flags } = points;
    let first = 0;
    for (; first < points.length; first++) {
        if ((flags[first] & POINT_OFF_MESH) !== 0) break;
        const dx = position[0] - positions[first * 3];
        const dy = position[1] - positions[first * 3 + 1];
        const dz = position[2] - positions[first * 3 + 2];
        if (Math.sqrt(dx * dx + dy * dy + dz * dz) > MIN_CORNER_DISTANCE) break;
    }
    for (let i = first; i < points.length; i++) if ((flags[i] & POINT_OFF_MESH) !== 0) points.length = i + 1;
    return first;
}

/** Whether the next `maxLookAhead` nodes still exist and pass the filter. */
export function isPathValid(navMesh: NavMesh, path: RefList, maxLookAhead: number, filter: QueryFilter): boolean {
    return areValid(navMesh, path.refs, 0, Math.min(path.length, maxLookAhead), filter);
}

/** Whether nodes still exist and pass the filter. */
export function areValid(navMesh: NavMesh, refs: Int32Array, first: number, count: number, filter: QueryFilter): boolean {
    const { includeFlags, excludeFlags, passes } = filter;
    for (let i = first; i < first + count; i++) {
        const node = nodeRow(navMesh, refs[i]);
        if (node === -1 || !canEnter(navMesh, node, includeFlags, excludeFlags, passes)) return false;
    }
    return true;
}

/** Moves the start to a polygon that isn't connected to the rest of the path, after the old one disappeared. */
export function fixStart(path: RefList, ref: number) {
    if (path.length < 3) {
        const hasLast = path.length > 0;
        const last = lastOf(path);
        path.length = 0;
        pushRef(path, ref);
        pushRef(path, NO_REF);
        if (hasLast) pushRef(path, last);
    } else {
        path.refs[0] = ref;
        path.refs[1] = NO_REF;
    }
}

/** Continues on the other side of an off-mesh connection on the path, and copies where that is to `end`. */
export function moveOverOffMeshConnection(end: Vec3, navMesh: NavMesh, path: RefList, connection: number): boolean {
    let index = 0;
    while (index < path.length && path.refs[index] !== connection) index++;
    if (index === 0 || index === path.length) return false;
    const before = path.refs[index - 1];
    removeFirst(path, index + 1);
    return readCrossing(navMesh, from, end, nodeRow(navMesh, before), nodeRow(navMesh, connection)) !== NO_REF;
}

/** Looks for a shorter path nearby. Agents that are pushed off their path can end up with a detour. */
export function optimizePath(
    world: World,
    { path: found }: CrowdScratch,
    path: RefList,
    position: Vec3,
    target: Vec3,
    filter: QueryFilter,
) {
    if (path.length < 3) return;
    const { startSlicedSearch, updateSlicedSearch, finishPartialSearch } = queryActions(world);
    const search = takeQuickSearch(world);
    startSlicedSearch(search, firstOf(path), lastOf(path), position, target, filter);
    updateSlicedSearch(search, MAX_TOPOLOGY_ITERATIONS);
    if (finishPartialSearch(found, search, path)) mergeShortcut(path, found.nodes);
}

/** Takes a shortcut when a point further along the path can be seen from the position. `range` is how far to look. */
export function takeShortcut(
    world: World,
    { ray }: CrowdScratch,
    path: RefList,
    position: Vec3,
    next: Vec3,
    range: number,
    filter: QueryFilter,
) {
    const dx = next[0] - position[0];
    const dz = next[2] - position[2];
    const distance = Math.sqrt(dx * dx + dz * dz);
    if (distance < 0.01 || path.length === 0) return;
    // Look a bit further, which helps in open fields that are split into tiles.
    const scale = range / Math.min(distance + 0.01, range);
    vec3.set(goal, position[0] + dx * scale, position[1] + (next[1] - position[1]) * scale, position[2] + dz * scale);
    raycast(ray, world, path.refs[0], position, goal, filter);
    if (ray.path.length > 1 && ray.t > 0.99) mergeShortcut(path, ray.path);
}

/** Replaces the start of the path with another way to get to a node on it. */
function mergeShortcut(path: RefList, visited: RefList) {
    // The furthest node of the path that was visited.
    for (let inPath = path.length - 1; inPath >= 0; inPath--) {
        const ref = path.refs[inPath];
        let inVisited = visited.length - 1;
        while (inVisited >= 0 && visited.refs[inVisited] !== ref) inVisited--;
        if (inVisited < 0) continue;
        if (inVisited === 0) return;
        growRefs(path, path.length - inPath + inVisited);
        path.refs.copyWithin(inVisited, inPath, path.length);
        for (let i = 0; i < inVisited; i++) path.refs[i] = visited.refs[i];
        path.length += inVisited - inPath;
        return;
    }
}

/** Whether the agent is within `threshold` of the end of its path. */
export function isAgentAtTarget(agent: Entity, threshold: number): boolean {
    if (!agent.has(Following)) return false;
    const { count, positions, flags } = agent.get(Corners)!;
    let end = agent.get(Corridor)!.target as Vec3;
    if (count > 0) {
        if ((flags[count - 1] & POINT_END) === 0) return false;
        end = vec3.fromBuffer(vec3.create(), positions, count * 3 - 3);
    } else if (!agent.has(Walking)) {
        return false;
    }
    // A walking agent without corners is right at the end of its path: corners that are too close are left out.
    return vec3.distance(agent.get(Motion)!.position as Vec3, end) <= threshold;
}
