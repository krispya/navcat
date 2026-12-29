// Path searches that are spread out over time. Each is an entity, and `SearchState` says how far along it is.
//
// A search changes its state right away, so these can't be used inside a walk, where Koota waits with that until the end.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { nodeRow } from '../nav-mesh/nodes';
import { type NavMesh, navMeshOf } from '../nav-mesh/tables';
import {
    Complete,
    createPathSearch,
    Failed,
    InProgress,
    PathSearch,
    Ready,
    SearchPool,
    SearchState,
    Unreachable,
} from '../nav-mesh/traits';
import type { int } from '../shared/integers';
import { isFiniteVec3, type RefList } from '../shared/lists';
import { releaseRow, takeRow } from '../shared/rows';
import { DEFAULT_FILTER, type QueryFilter } from './filter';
import type { NodePath } from './node-path';
import {
    EXHAUSTED,
    FOUND,
    reserveSearches,
    resetSearch,
    runAnyAngle,
    runSearch,
    startSearch,
    traceSearch,
    traceShortcuts,
} from './search';

const ANY_ANGLE_RAYCAST_DISTANCE = 5;

/**
 * Adds a path search. Give its memory back with `releaseSlicedSearch`.
 *
 * Call `startSlicedSearch`, then `updateSlicedSearch` while the search is `InProgress`, and `finishSlicedSearch`.
 */
export function takeSlicedSearch(world: World): Entity {
    const navMesh = navMeshOf(world);
    const pool = world.get(SearchPool)!;
    if (pool.searches.unused === 0) reserveSearches(navMesh, pool.searches.count + 1, pool.size);
    const row = takeRow(pool.searches, navMesh.searches.nextUnused);
    return world.spawn(PathSearch(createPathSearch(row)), SearchState);
}

/** Destroys a path search. Another one can then use its memory. */
export function releaseSlicedSearch(world: World, search: Entity) {
    const { row } = search.get(PathSearch)!;
    releaseRow(world.get(SearchPool)!.searches, navMeshOf(world).searches.nextUnused, row);
    search.destroy();
}

function finishAt(navMesh: NavMesh, out: NodePath, search: Entity, visit: int): boolean {
    const { row, endRef, filter, isAnyAngle } = search.get(PathSearch)!;
    const { nodes } = out;
    const hasFailed = search.has(Failed) || visit === -1;
    SearchState.enter(search, Ready);
    nodes.length = 0;
    out.complete = false;
    if (hasFailed) return false;
    if (isAnyAngle) traceShortcuts(navMesh, nodes, row, visit, filter, true);
    else traceSearch(navMesh, nodes, row, visit, true);
    out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRef;
    return true;
}

/** Starts a new search. With `isAnyAngle`, the search takes shortcuts found with raycasts, for straighter paths. */
export function startSlicedSearch(
    world: World,
    search: Entity,
    startRef: number,
    endRef: number,
    start: Vec3,
    end: Vec3,
    filter: QueryFilter = DEFAULT_FILTER,
    isAnyAngle = false,
) {
    const navMesh = navMeshOf(world);
    const goal = search.get(PathSearch)!;
    const { row } = goal;
    resetSearch(navMesh, row);
    goal.startRef = startRef;
    goal.endRef = endRef;
    vec3.copy(goal.end, end);
    goal.filter = filter;
    goal.isAnyAngle = isAnyAngle;
    const first = nodeRow(navMesh, startRef);
    if (first === -1 || nodeRow(navMesh, endRef) === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) {
        SearchState.enter(search, Failed);
        return;
    }
    startSearch(navMesh, row, first, start, end);
    SearchState.enter(search, startRef === endRef ? Complete : InProgress);
}

/** Visits up to `maxIterations` nodes. Returns how many were visited. */
export function updateSlicedSearch(world: World, search: Entity, maxIterations: number): number {
    const navMesh = navMeshOf(world);
    const { openCount: openCounts, iterations: iterationCounts } = navMesh.searches;
    if (!search.has(InProgress)) return 0;
    const { row, startRef, endRef, end, filter, isAnyAngle } = search.get(PathSearch)!;
    const last = nodeRow(navMesh, endRef);
    if (nodeRow(navMesh, startRef) === -1 || last === -1) {
        SearchState.enter(search, Failed);
        return 0;
    }
    const result = isAnyAngle
        ? runAnyAngle(navMesh, row, filter, last, end, true, maxIterations, ANY_ANGLE_RAYCAST_DISTANCE)
        : runSearch(navMesh, row, filter, last, end, true, maxIterations);
    if (result === FOUND) SearchState.enter(search, Complete);
    else if (result === EXHAUSTED || openCounts[row] === 0) SearchState.enter(search, Unreachable);
    return iterationCounts[row];
}

/** Finds the path to the end, or to the node nearest to the end that was visited. Returns `false` when the search failed. */
export function finishSlicedSearch(out: NodePath, world: World, search: Entity): boolean {
    const navMesh = navMeshOf(world);
    const { best: bests } = navMesh.searches;
    return finishAt(navMesh, out, search, bests[search.get(PathSearch)!.row]);
}

/**
 * Finds the path to the node furthest along `existingPath` that was visited, for searches that are cut short. Without one, this is
 * the same as `finishSlicedSearch`.
 */
export function finishPartialSearch(out: NodePath, world: World, search: Entity, existingPath: RefList): boolean {
    const navMesh = navMeshOf(world);
    const { first: firsts, count: counts } = navMesh.searches;
    const { ref: visitRefs } = navMesh.visits;
    const { row } = search.get(PathSearch)!;
    const first = firsts[row];
    const count = counts[row];
    for (let i = existingPath.length - 1; i >= 0; i--) {
        const ref = existingPath.refs[i];
        for (let visit = 0; visit < count; visit++) {
            if (visitRefs[first + visit] === ref) return finishAt(navMesh, out, search, visit);
        }
    }
    return finishSlicedSearch(out, world, search);
}
