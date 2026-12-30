// Path searches that are spread out over time. Each is an entity, and `SearchState` says how far along it is.
//
// A search changes its state right away, so these can't be used inside a walk, where Koota waits with that until the end.

import { createActions, type Entity } from 'koota';
import { type Vec3, vec3 } from 'math';
import { DEFAULT_FILTER, type QueryFilter } from '../nav-mesh/filter';
import { nodeRow } from '../nav-mesh/nodes';
import { releaseRow, takeRow } from '../nav-mesh/rows';
import { isFiniteVec3 } from '../shared/geometry';
import type { int } from '../shared/integers';
import type { RefList } from '../shared/lists';
import { openMemory, reserveSearches } from './memory';
import type { NodePath } from './node-path';
import { EXHAUSTED, FOUND, resetSearch, runAnyAngle, runSearch, startSearch, traceSearch, traceShortcuts } from './search';
import {
    Complete,
    createPathSearch,
    Failed,
    InProgress,
    PathSearch,
    type QueryMemory,
    Ready,
    SearchState,
    Unreachable,
} from './traits';

const ANY_ANGLE_RAYCAST_DISTANCE = 5;

/** What to do with path searches. */
export const queryActions = createActions((world) => {
    function finishAt(memory: QueryMemory, out: NodePath, search: Entity, visit: int): boolean {
        const { row, startRef, endRef, filter, isAnyAngle } = search.get(PathSearch)!;
        const { nodes } = out;
        // The start is also gone when the nav mesh was replaced since the last update.
        const hasFailed = search.has(Failed) || visit === -1 || nodeRow(memory.navMesh, startRef) === -1;
        SearchState.enter(search, Ready);
        nodes.length = 0;
        out.complete = false;
        if (hasFailed) return false;
        if (isAnyAngle) traceShortcuts(memory, nodes, row, visit, filter, true);
        else traceSearch(memory, nodes, row, visit, true);
        out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRef;
        return true;
    }

    /** Finds the path to the end, or to the node nearest to the end that was visited. Returns `false` when the search failed. */
    function finishSlicedSearch(out: NodePath, search: Entity): boolean {
        const memory = openMemory(world);
        const { best: bests } = memory.searches;
        return finishAt(memory, out, search, bests[search.get(PathSearch)!.row]);
    }

    return {
        finishSlicedSearch,

        /**
         * Adds a path search. Give its memory back with `releaseSlicedSearch`.
         *
         * Call `startSlicedSearch`, then `updateSlicedSearch` while the search is `InProgress`, and `finishSlicedSearch`.
         */
        takeSlicedSearch(): Entity {
            const memory = openMemory(world);
            const { pool, searches } = memory;
            if (pool.searches.unused === 0) reserveSearches(memory, pool.searches.count + 1, pool.size);
            const row = takeRow(pool.searches, searches.nextUnused);
            return world.spawn(PathSearch(createPathSearch(row)), SearchState);
        },

        /** Destroys a path search. Another one can then use its memory. */
        releaseSlicedSearch(search: Entity) {
            const { pool, searches } = openMemory(world);
            releaseRow(pool.searches, searches.nextUnused, search.get(PathSearch)!.row);
            search.destroy();
        },

        /** Starts a new search. With `isAnyAngle`, the search takes shortcuts found with raycasts, for straighter paths. */
        startSlicedSearch(
            search: Entity,
            startRef: number,
            endRef: number,
            start: Vec3,
            end: Vec3,
            filter: QueryFilter = DEFAULT_FILTER,
            isAnyAngle = false,
        ) {
            const memory = openMemory(world);
            const { navMesh } = memory;
            const goal = search.get(PathSearch)!;
            const { row } = goal;
            resetSearch(memory, row);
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
            startSearch(memory, row, first, start, end);
            SearchState.enter(search, startRef === endRef ? Complete : InProgress);
        },

        /** Visits up to `maxIterations` nodes. Returns how many were visited. */
        updateSlicedSearch(search: Entity, maxIterations: number): number {
            const memory = openMemory(world);
            const { navMesh } = memory;
            if (!search.has(InProgress)) return 0;
            const { row, startRef, endRef, end, filter, isAnyAngle } = search.get(PathSearch)!;
            const last = nodeRow(navMesh, endRef);
            if (nodeRow(navMesh, startRef) === -1 || last === -1) {
                SearchState.enter(search, Failed);
                return 0;
            }
            const { openCount: openCounts, iterations: iterationCounts } = memory.searches;
            const result = isAnyAngle
                ? runAnyAngle(memory, row, filter, last, end, true, maxIterations, ANY_ANGLE_RAYCAST_DISTANCE)
                : runSearch(memory, row, filter, last, end, true, maxIterations);
            if (result === FOUND) SearchState.enter(search, Complete);
            else if (result === EXHAUSTED || openCounts[row] === 0) SearchState.enter(search, Unreachable);
            return iterationCounts[row];
        },

        /**
         * Finds the path to the node furthest along `existingPath` that was visited, for searches that are cut short. Without one, this
         * is the same as `finishSlicedSearch`.
         */
        finishPartialSearch(out: NodePath, search: Entity, existingPath: RefList): boolean {
            const memory = openMemory(world);
            const { first: firsts, count: counts } = memory.searches;
            const { ref: visitRefs } = memory.visits;
            const { row } = search.get(PathSearch)!;
            const first = firsts[row];
            const count = counts[row];
            for (let i = existingPath.length - 1; i >= 0; i--) {
                const ref = existingPath.refs[i];
                for (let visit = 0; visit < count; visit++) {
                    if (visitRefs[first + visit] === ref) return finishAt(memory, out, search, visit);
                }
            }
            return finishSlicedSearch(out, search);
        },
    };
});
