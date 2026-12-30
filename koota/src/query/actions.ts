// Path searches that are spread out over time. Each is an entity, and `SearchState` says how far along it is.
//
// A search changes its state right away, so these can't be used inside a walk, where Koota waits with that until the end.

import { createActions, type Entity, type World } from 'koota';
import type { Vec3 } from 'math';
import { DEFAULT_FILTER, type QueryFilter } from '../nav-mesh/filter';
import { nodeRow } from '../nav-mesh/nodes';
import { releaseRow, takeRow } from '../nav-mesh/rows';
import { isFiniteVec3 } from '../shared/geometry';
import type { int } from '../shared/integers';
import type { RefList } from '../shared/lists';
import { reserveMemory, reserveSearches } from './memory';
import type { NodePath } from './node-path';
import { EXHAUSTED, FOUND, resetSearch, runAnyAngle, runSearch, startSearch, traceSearch, traceShortcuts } from './search';
import {
    Complete,
    Failed,
    InProgress,
    PathFilter,
    PathSearch,
    Ready,
    Searches,
    SearchesInUse,
    SearchPool,
    SearchState,
    Unreachable,
    Visits,
} from './traits';

const ANY_ANGLE_RAYCAST_DISTANCE = 5;

/** What to do with path searches. */
export const queryActions = createActions((world) => {
    function finishAt(world: World, out: NodePath, search: Entity, visit: int): boolean {
        const { row, startRef, endRef, isAnyAngle } = search.get(PathSearch)!;
        const { nodes } = out;
        // The start is also gone when the nav mesh was replaced since the last update.
        const hasFailed = search.has(Failed) || visit === -1 || nodeRow(world, startRef) === -1;
        SearchState.enter(search, Ready);
        nodes.length = 0;
        out.complete = false;
        if (hasFailed) return false;
        if (isAnyAngle) traceShortcuts(world, nodes, row, visit, search.get(PathFilter)!, true);
        else traceSearch(world, nodes, row, visit, true);
        out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRef;
        return true;
    }

    /** Finds the path to the end, or to the node nearest to the end that was visited. Returns `false` when the search failed. */
    function finishSlicedSearch(out: NodePath, search: Entity): boolean {
        reserveMemory(world);
        const { best: bests } = world.get(Searches)!.columns;
        return finishAt(world, out, search, bests[search.get(PathSearch)!.row]);
    }

    return {
        finishSlicedSearch,

        /**
         * Adds a path search. Give its memory back with `releaseSlicedSearch`.
         *
         * Call `startSlicedSearch`, then `updateSlicedSearch` while the search is `InProgress`, and `finishSlicedSearch`.
         */
        takeSlicedSearch(): Entity {
            const searches = world.get(Searches)!.columns;
            reserveMemory(world);
            const inUse = world.get(SearchesInUse)!;
            if (inUse.unused === 0) reserveSearches(world, inUse.count + 1, world.get(SearchPool)!.size);
            const row = takeRow(world, SearchesInUse, searches.nextUnused);
            return world.spawn(PathSearch({ row }), PathFilter(DEFAULT_FILTER), SearchState);
        },

        /** Destroys a path search. Another one can then use its memory. */
        releaseSlicedSearch(search: Entity) {
            const { nextUnused } = world.get(Searches)!.columns;
            releaseRow(world, SearchesInUse, nextUnused, search.get(PathSearch)!.row);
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
            reserveMemory(world);
            const { row } = search.get(PathSearch)!;
            resetSearch(world, row);
            search.set(PathSearch, { startRef, endRef, end, isAnyAngle });
            search.set(PathFilter, filter);
            const first = nodeRow(world, startRef);
            if (first === -1 || nodeRow(world, endRef) === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) {
                SearchState.enter(search, Failed);
                return;
            }
            startSearch(world, row, first, start, end);
            SearchState.enter(search, startRef === endRef ? Complete : InProgress);
        },

        /** Visits up to `maxIterations` nodes. Returns how many were visited. */
        updateSlicedSearch(search: Entity, maxIterations: number): number {
            reserveMemory(world);
            if (!search.has(InProgress)) return 0;
            const { row, startRef, endRef, end, isAnyAngle } = search.get(PathSearch)!;
            const filter = search.get(PathFilter)!;
            const last = nodeRow(world, endRef);
            if (nodeRow(world, startRef) === -1 || last === -1) {
                SearchState.enter(search, Failed);
                return 0;
            }
            const { openCount: openCounts, iterations: iterationCounts } = world.get(Searches)!.columns;
            const result = isAnyAngle
                ? runAnyAngle(world, row, filter, last, end, true, maxIterations, ANY_ANGLE_RAYCAST_DISTANCE)
                : runSearch(world, row, filter, last, end, true, maxIterations);
            if (result === FOUND) SearchState.enter(search, Complete);
            else if (result === EXHAUSTED || openCounts[row] === 0) SearchState.enter(search, Unreachable);
            return iterationCounts[row];
        },

        /**
         * Finds the path to the node furthest along `existingPath` that was visited, for searches that are cut short. Without one, this
         * is the same as `finishSlicedSearch`.
         */
        finishPartialSearch(out: NodePath, search: Entity, existingPath: RefList): boolean {
            reserveMemory(world);
            const { first: firsts, count: counts } = world.get(Searches)!.columns;
            const { ref: visitRefs } = world.get(Visits)!.columns;
            const { row } = search.get(PathSearch)!;
            const first = firsts[row];
            const count = counts[row];
            for (let i = existingPath.length - 1; i >= 0; i--) {
                const ref = existingPath.refs[i];
                for (let visit = 0; visit < count; visit++) {
                    if (visitRefs[first + visit] === ref) return finishAt(world, out, search, visit);
                }
            }
            return finishSlicedSearch(out, search);
        },
    };
});
