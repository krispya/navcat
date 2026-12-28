// Path searches that are spread out over time. Each is an entity, and `SearchState` says how far along it is.
//
// A search changes its state right away, so these can't be used inside a walk, where Koota waits with that until the end.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import {
    Complete,
    Failed,
    InProgress,
    PathGoal,
    Ready,
    Search,
    SearchPool,
    SearchState,
    Unreachable,
    Unused,
    Visits,
} from '../nav-mesh/traits';
import type { int } from '../shared/integers';
import { isFiniteVec3, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import { DEFAULT_FILTER, type QueryFilter } from './filter';
import type { NodePath } from './node-path';
import { EXHAUSTED, FOUND, reserveSearches, searchLoops } from './search';

const ANY_ANGLE_RAYCAST_DISTANCE = 5;

/**
 * Takes a search that nobody uses. Give it back with `releaseSlicedSearch`.
 *
 * Call `startSlicedSearch`, then `updateSlicedSearch` while the search is `InProgress`, and `finishSlicedSearch`.
 */
export function takeSlicedSearch(world: World): Entity {
    // With `Search`, Koota only looks at the rows of the searches. A state alone is looked for among all entities.
    const unused = world.queryFirst(Unused, Search);
    if (unused !== undefined) {
        SearchState.enter(unused, Ready);
        return unused;
    }
    const navMesh = navMeshOf(world);
    const { count, size } = world.get(SearchPool)!;
    reserveSearches(navMesh, count + 1, size);
    const search = navMesh.searchEntities[count];
    search.add(SearchState);
    return search;
}

export function releaseSlicedSearch(search: Entity) {
    SearchState.enter(search, Unused);
}

/** The steps of a search that is spread out over time, as loops over the columns of a world. */
export const slicedLoops = overTables(
    [PathGoal, Search, Visits],
    (
        { startRef: startRefs, endRef: endRefs, end: goals, filter: filters, isAnyAngle: anyAngles },
        { first: firsts, count: counts, openCount: openCounts, best: bests, iterations: iterationCounts },
        { ref: visitRefs },
        world,
    ) => {
        const { hasNode } = nodeLoops(world);
        const { resetSearch, startSearch, runSearch, runAnyAngle, traceSearch, traceShortcuts } = searchLoops(world);

        function startSlicedSearch(
            search: Entity,
            startRef: number,
            endRef: number,
            start: Vec3,
            end: Vec3,
            filter: QueryFilter,
            isAnyAngle: boolean,
        ) {
            const row = navMeshOf(world).searchRow.get(search)!;
            resetSearch(row);
            startRefs[row] = startRef;
            endRefs[row] = endRef;
            vec3.copy(goals[row], end);
            filters[row] = filter;
            anyAngles[row] = isAnyAngle;
            if (!hasNode(startRef) || !hasNode(endRef) || !isFiniteVec3(start) || !isFiniteVec3(end)) {
                SearchState.enter(search, Failed);
                return;
            }
            startSearch(row, startRef >>> 1, start, end);
            SearchState.enter(search, startRef === endRef ? Complete : InProgress);
        }

        function updateSlicedSearch(search: Entity, maxIterations: number): number {
            if (!search.has(InProgress)) return 0;
            const row = navMeshOf(world).searchRow.get(search)!;
            const endRef = endRefs[row];
            if (!hasNode(startRefs[row]) || !hasNode(endRef)) {
                SearchState.enter(search, Failed);
                return 0;
            }
            const end = goals[row];
            const filter = filters[row];
            const result = anyAngles[row]
                ? runAnyAngle(row, filter, endRef >>> 1, end, true, maxIterations, ANY_ANGLE_RAYCAST_DISTANCE)
                : runSearch(row, filter, endRef >>> 1, end, true, maxIterations);
            if (result === FOUND) SearchState.enter(search, Complete);
            else if (result === EXHAUSTED || openCounts[row] === 0) SearchState.enter(search, Unreachable);
            return iterationCounts[row];
        }

        function finishSlicedSearch(out: NodePath, search: Entity): boolean {
            const row = navMeshOf(world).searchRow.get(search)!;
            return finishAt(out, search, row, bests[row]);
        }

        function finishPartialSearch(out: NodePath, search: Entity, existingPath: RefList): boolean {
            const row = navMeshOf(world).searchRow.get(search)!;
            const first = firsts[row];
            const count = counts[row];
            for (let i = existingPath.length - 1; i >= 0; i--) {
                const ref = existingPath.refs[i];
                for (let visit = 0; visit < count; visit++) {
                    if (visitRefs[first + visit] === ref) return finishAt(out, search, row, visit);
                }
            }
            return finishSlicedSearch(out, search);
        }

        function finishAt(out: NodePath, search: Entity, row: int, visit: int): boolean {
            const { nodes } = out;
            const hasFailed = search.has(Failed) || visit === -1;
            SearchState.enter(search, Ready);
            nodes.length = 0;
            out.complete = false;
            if (hasFailed) return false;
            if (anyAngles[row]) traceShortcuts(nodes, row, visit, filters[row], true);
            else traceSearch(nodes, row, visit, true);
            out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRefs[row];
            return true;
        }

        return { startSlicedSearch, updateSlicedSearch, finishSlicedSearch, finishPartialSearch };
    },
);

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
    loopsOf(navMeshOf(world)).sliced.startSlicedSearch(search, startRef, endRef, start, end, filter, isAnyAngle);
}

/** Visits up to `maxIterations` nodes. Returns how many were visited. */
export function updateSlicedSearch(world: World, search: Entity, maxIterations: number): number {
    return loopsOf(navMeshOf(world)).sliced.updateSlicedSearch(search, maxIterations);
}

/** Finds the path to the end, or to the node nearest to the end that was visited. Returns `false` when the search failed. */
export function finishSlicedSearch(out: NodePath, world: World, search: Entity): boolean {
    return loopsOf(navMeshOf(world)).sliced.finishSlicedSearch(out, search);
}

/**
 * Finds the path to the node furthest along `existingPath` that was visited, for searches that are cut short. Without one, this is
 * the same as `finishSlicedSearch`.
 */
export function finishPartialSearch(out: NodePath, world: World, search: Entity, existingPath: RefList): boolean {
    return loopsOf(navMeshOf(world)).sliced.finishPartialSearch(out, search, existingPath);
}
