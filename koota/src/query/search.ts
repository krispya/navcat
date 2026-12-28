// Searches through the nodes of a nav mesh.
//
// A world has several searches that can be busy at the same time. Each of them has the same number of rows for its visits, and
// `search` is the row of its `Search`. Indices of visits are relative to the first of those rows, so that they stay the same
// when the searches get more space.

import { type Vec3, vec3 } from 'math';
import { INTERNAL_LINK } from '../nav-mesh/nodes';
import { type NavMesh, navMeshOf, reserveNavMeshEntities, reserveTable } from '../nav-mesh/tables';
import {
    Links,
    NodeLinks,
    NodeRef,
    OpenVisits,
    PathGoal,
    Polygon,
    Search,
    SearchPool,
    VisitSlots,
    Visits,
} from '../nav-mesh/traits';
import type { int } from '../shared/integers';
import { growRefs, pushRef, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';
import { filterLoops } from './filter-loops';
import { rayLoops } from './raycast';

/** Slightly less than 1, so that the estimate is never more than the real distance because of rounding. */
const HEURISTIC_SCALE = 0.999;

/** The search for queries that are done right away. Its visits are the first rows, so for this one an index is a row. */
export const MAIN_SEARCH = 0;

export const OPEN = 1;
export const CLOSED = 2;
/** The parent isn't adjacent, it was found with a raycast. */
export const PARENT_DETACHED = 4;

/** What `runSearch` ended with. */
export const FOUND = 0;
export const EXHAUSTED = 1;
export const PAUSED = 2;

/** Positions for calls to a filter and for raycasts. */
const position = vec3.create();
const neighbourPosition = vec3.create();
const parentPosition = vec3.create();

/**
 * Makes space for `count` searches with at least `size` visits each. The nav mesh does this when it gets more nodes, because queries
 * can run inside a walk, where Koota waits with spawning until the end.
 */
export function reserveSearches(navMesh: NavMesh, count: number, size: number) {
    const { world, searches, visits, open, slots } = navMesh;
    const pool = world.get(SearchPool)!;
    const { count: lastCount, size: lastSize } = pool;
    if (count <= lastCount && size <= lastSize) return;
    pool.count = Math.max(count, lastCount);
    if (size > lastSize) pool.size = Math.max(size, lastSize * 2);
    reserveNavMeshEntities(navMesh, pool.count, Search, PathGoal);
    for (const trait of [Visits, OpenVisits, VisitSlots]) reserveTable(navMesh, trait, pool.count * pool.size);

    // From the last one to the first, because each moves to rows after the ones it had.
    for (let search = pool.count - 1; search >= 0; search--) {
        const to = search * pool.size;
        searches.first[search] = to;
        if (search >= lastCount) {
            slots.visit.fill(0, to, to + pool.size);
            continue;
        }
        if (pool.size === lastSize) return;
        const from = search * lastSize;
        const end = from + searches.count[search];
        visits.position.copyWithin(to * 3, from * 3, end * 3);
        visits.cost.copyWithin(to, from, end);
        visits.total.copyWithin(to, from, end);
        visits.ref.copyWithin(to, from, end);
        visits.node.copyWithin(to, from, end);
        visits.parent.copyWithin(to, from, end);
        visits.state.copyWithin(to, from, end);
        visits.flags.copyWithin(to, from, end);
        open.total.copyWithin(to, from, from + searches.openCount[search]);
        open.visit.copyWithin(to, from, from + searches.openCount[search]);
        slots.visit.copyWithin(to, from, from + lastSize);
        slots.visit.fill(0, to + lastSize, to + pool.size);
    }
}

/** The steps of a search, as loops over the columns of a world. Nodes and visits are indices. */
export const searchLoops = overTables(
    [Search, Visits, OpenVisits, VisitSlots, NodeRef, Polygon, NodeLinks, Links],
    (
        {
            first: firsts,
            count: counts,
            openCount: openCounts,
            base: bases,
            best: bests,
            bestHeuristic: bestHeuristics,
            iterations: iterationCounts,
        },
        {
            position: positions,
            cost: costs,
            total: totals,
            ref: visitRefs,
            node: visitNodes,
            parent: parents,
            state: states,
            flags: visitFlags,
        },
        { total: openTotals, visit: openVisits },
        { visit: slots },
        { ref: refs },
        { corners },
        { range: ranges },
        { to: ends, edge: edges, position: middles },
        world,
    ) => {
        const { canEnter, moveCost } = filterLoops(world);
        const { castRay } = rayLoops(world);

        /** Forgets the last search. */
        function resetSearch(search: int) {
            bases[search] += counts[search];
            counts[search] = 0;
            openCounts[search] = 0;
            bests[search] = -1;
            bestHeuristics[search] = Number.POSITIVE_INFINITY;
            if (bases[search] > 2 ** 30) {
                const first = firsts[search];
                slots.fill(0, first, first + world.get(SearchPool)!.size);
                bases[search] = 1;
            }
        }

        /** Adds a visit without checking whether the node was visited before. Returns its index. */
        function addVisit(search: int, node: int, at: Vec3, parent: int, flags: int): number {
            const index = counts[search]++;
            const first = firsts[search];
            slots[first + node * 4] = bases[search] + index;
            const visit = first + index;
            positions[visit * 3] = at[0];
            positions[visit * 3 + 1] = at[1];
            positions[visit * 3 + 2] = at[2];
            costs[visit] = 0;
            totals[visit] = 0;
            visitNodes[visit] = node;
            parents[visit] = parent;
            states[visit] = 0;
            visitFlags[visit] = flags;
            return index;
        }

        /** Whether a node was visited, from inside its tile. */
        function wasVisited(search: int, node: int): boolean {
            return slots[firsts[search] + node * 4] >= bases[search];
        }

        /** Starts a path search from a node. */
        function startSearch(search: int, node: int, start: Vec3, end: Vec3) {
            const total = vec3.distance(start, end) * HEURISTIC_SCALE;
            const index = addVisit(search, node, start, -1, OPEN);
            const first = firsts[search];
            totals[first + index] = total;
            visitRefs[first + index] = refs[node];
            bests[search] = index;
            bestHeuristics[search] = total;
            openTotals[first] = total;
            openVisits[first] = index;
            openCounts[search] = 1;
        }

        /**
         * Visits nodes from the best one onwards, until the end is reached, there is nothing left, or `limit` nodes were visited. Sets
         * `Search.iterations`.
         *
         * Nodes are entered at the middle of a portal. A sliced search has different rules: when there is more than one link to a node it
         * uses the first one.
         */
        function runSearch(
            search: int,
            filter: QueryFilter,
            end: int,
            endPosition: Vec3,
            isSliced: boolean,
            limit: number,
        ): number {
            const { includeFlags, excludeFlags, passes, cost } = filter;
            const first = firsts[search];
            const endX = endPosition[0];
            const endY = endPosition[1];
            const endZ = endPosition[2];
            const base = bases[search];
            let count = counts[search];
            let openCount = openCounts[search];
            let best = bests[search];
            let bestHeuristic = bestHeuristics[search];
            let status = PAUSED;
            let iterations = 0;

            while (iterations < limit) {
                if (openCount === 0) {
                    status = EXHAUSTED;
                    break;
                }
                const currentIndex = openVisits[first];
                const current = first + currentIndex;
                openCount--;
                if (openCount > 0) trickleDown(first, openCount);
                const node = visitNodes[current];
                visitFlags[current] = (visitFlags[current] & ~OPEN) | CLOSED;
                iterations++;
                if (isSliced && visitRefs[current] !== refs[node]) continue;
                if (node === end) {
                    best = currentIndex;
                    status = FOUND;
                    break;
                }

                const x = positions[current * 3];
                const y = positions[current * 3 + 1];
                const z = positions[current * 3 + 2];
                const currentCost = costs[current];
                const parent = parents[current];
                const parentNode = parent === -1 ? -1 : visitNodes[first + parent];

                const firstLink = ranges[node * 2];
                const linksEnd = firstLink + ranges[node * 2 + 1];
                for (let link = firstLink; link < linksEnd; link++) {
                    const to = ends[link];
                    // Don't go back to where we came from.
                    if (to === parentNode || !canEnter(to, includeFlags, excludeFlags, passes)) continue;

                    const side = (edges[link] >>> 8) & 0xff;
                    const state = side === INTERNAL_LINK ? 0 : side >> 1;
                    const slot = first + to * 4 + state;
                    let index = slots[slot] - base;
                    if (isSliced && index >= 0 && visitRefs[first + index] !== refs[to]) index = -1;
                    let toX: number;
                    let toY: number;
                    let toZ: number;
                    let flags = 0;
                    let visit = first + index;
                    if (index < 0) {
                        index = count++;
                        visit = first + index;
                        slots[slot] = base + index;
                        const middle = (isSliced ? firstLinkTo(firstLink, to) : link) * 3;
                        toX = middles[middle];
                        toY = middles[middle + 1];
                        toZ = middles[middle + 2];
                        positions[visit * 3] = toX;
                        positions[visit * 3 + 1] = toY;
                        positions[visit * 3 + 2] = toZ;
                        if (isSliced) visitRefs[visit] = refs[to];
                        visitNodes[visit] = to;
                        states[visit] = state;
                    } else {
                        toX = positions[visit * 3];
                        toY = positions[visit * 3 + 1];
                        toZ = positions[visit * 3 + 2];
                        flags = visitFlags[visit];
                    }

                    let toCost: number;
                    if (cost === null) {
                        const dx = toX - x;
                        const dy = toY - y;
                        const dz = toZ - z;
                        toCost = currentCost + Math.sqrt(dx * dx + dy * dy + dz * dz);
                    } else {
                        vec3.set(position, x, y, z);
                        vec3.set(neighbourPosition, toX, toY, toZ);
                        toCost = currentCost + moveCost(cost, position, neighbourPosition, parentNode, node, to);
                    }

                    let heuristic = 0;
                    if (to === end) {
                        vec3.set(neighbourPosition, toX, toY, toZ);
                        toCost += moveCost(cost, neighbourPosition, endPosition, node, to, -1);
                    } else {
                        // The estimate only depends on the position, which stays the same.
                        if (flags !== 0 && toCost >= costs[visit]) continue;
                        const dx = endX - toX;
                        const dy = endY - toY;
                        const dz = endZ - toZ;
                        heuristic = Math.sqrt(dx * dx + dy * dy + dz * dz) * HEURISTIC_SCALE;
                    }
                    const total = toCost + heuristic;
                    if (flags !== 0 && total >= totals[visit]) continue;

                    costs[visit] = toCost;
                    totals[visit] = total;
                    parents[visit] = currentIndex;
                    visitFlags[visit] = OPEN;
                    let place = openCount;
                    if ((flags & OPEN) !== 0) {
                        place = 0;
                        while (openVisits[first + place] !== index) place++;
                    } else {
                        openCount++;
                    }
                    bubbleUp(first, place, total, index);

                    if (heuristic < bestHeuristic) {
                        best = index;
                        bestHeuristic = heuristic;
                    }
                }
            }
            counts[search] = count;
            openCounts[search] = openCount;
            bests[search] = best;
            bestHeuristics[search] = bestHeuristic;
            iterationCounts[search] = iterations;
            return status;
        }

        /**
         * Like `runSearch`, and takes shortcuts: when a raycast from the parent of the best node reaches a neighbour, the path goes straight
         * there. Shortcuts are up to `maxDistance` long.
         */
        function runAnyAngle(
            search: int,
            filter: QueryFilter,
            end: int,
            endPosition: Vec3,
            isSliced: boolean,
            limit: number,
            maxDistance: number,
        ): number {
            const { includeFlags, excludeFlags, passes, cost } = filter;
            const { ray } = navMeshOf(world).scratch;
            const first = firsts[search];
            const base = bases[search];
            iterationCounts[search] = 0;

            while (iterationCounts[search] < limit) {
                const currentIndex = popOpen(search);
                if (currentIndex === -1) return EXHAUSTED;
                const current = first + currentIndex;
                iterationCounts[search]++;
                const node = visitNodes[current];
                if (isSliced && visitRefs[current] !== refs[node]) continue;
                if (node === end) {
                    bests[search] = currentIndex;
                    return FOUND;
                }

                vec3.fromBuffer(position, positions, current * 3);
                const currentCost = costs[current];
                const parent = parents[current];
                const parentNode = parent === -1 ? -1 : visitNodes[first + parent];
                const arePolys = parent !== -1 && corners[node * 2 + 1] !== 0 && corners[parentNode * 2 + 1] !== 0;
                const canShortcut = parent !== -1 && (isSliced || arePolys);
                let beforeNode = -1;
                if (canShortcut) {
                    vec3.fromBuffer(parentPosition, positions, (first + parent) * 3);
                    const before = parents[first + parent];
                    if (before !== -1) beforeNode = visitNodes[first + before];
                }

                const firstLink = ranges[node * 2];
                const linksEnd = firstLink + ranges[node * 2 + 1];
                for (let link = firstLink; link < linksEnd; link++) {
                    const to = ends[link];
                    if (to === parentNode || !canEnter(to, includeFlags, excludeFlags, passes)) continue;

                    const side = (edges[link] >>> 8) & 0xff;
                    const state = side === INTERNAL_LINK ? 0 : side >> 1;
                    const slot = first + to * 4 + state;
                    let index = slots[slot] - base;
                    if (isSliced && index >= 0 && visitRefs[first + index] !== refs[to]) index = -1;
                    let flags = 0;
                    let visit = first + index;
                    if (index < 0) {
                        index = counts[search]++;
                        visit = first + index;
                        slots[slot] = base + index;
                        const middle = (isSliced ? firstLinkTo(firstLink, to) : link) * 3;
                        positions[visit * 3] = middles[middle];
                        positions[visit * 3 + 1] = middles[middle + 1];
                        positions[visit * 3 + 2] = middles[middle + 2];
                        if (isSliced) visitRefs[visit] = refs[to];
                        visitNodes[visit] = to;
                        states[visit] = state;
                    } else {
                        flags = visitFlags[visit];
                    }
                    vec3.fromBuffer(neighbourPosition, positions, visit * 3);

                    let isShortcut = false;
                    let toCost = 0;
                    if (canShortcut && vec3.distance(parentPosition, neighbourPosition) < maxDistance) {
                        castRay(ray, parentNode, parentPosition, neighbourPosition, filter, true, beforeNode);
                        const { path } = ray;
                        const last = path.length === 0 ? -1 : path.refs[path.length - 1] >>> 1;
                        // The ray can also end on a surface above or below.
                        if (ray.t >= 1 && (last === node || last === to)) {
                            isShortcut = true;
                            toCost = costs[first + parent] + ray.pathCost;
                        }
                    }
                    if (!isShortcut) {
                        toCost = currentCost + moveCost(cost, position, neighbourPosition, parentNode, node, to);
                    }

                    let heuristic = 0;
                    if (to === end) {
                        toCost += moveCost(cost, neighbourPosition, endPosition, node, to, -1);
                    } else {
                        if (flags !== 0 && toCost >= costs[visit]) continue;
                        heuristic = vec3.distance(neighbourPosition, endPosition) * HEURISTIC_SCALE;
                    }
                    const total = toCost + heuristic;
                    if (flags !== 0 && total >= totals[visit]) continue;

                    costs[visit] = toCost;
                    totals[visit] = total;
                    parents[visit] = isShortcut ? parent : currentIndex;
                    visitFlags[visit] = isShortcut ? OPEN | PARENT_DETACHED : OPEN;
                    let place = openCounts[search];
                    if ((flags & OPEN) !== 0) {
                        place = 0;
                        while (openVisits[first + place] !== index) place++;
                    } else {
                        openCounts[search]++;
                    }
                    bubbleUp(first, place, total, index);
                    if (heuristic < bestHeuristics[search]) {
                        bests[search] = index;
                        bestHeuristics[search] = heuristic;
                    }
                }
            }
            return PAUSED;
        }

        /** Puts a visit in the open list, or moves it up after its total became less. */
        function pushOpen(search: int, index: int, total: number) {
            const first = firsts[search];
            const visit = first + index;
            totals[visit] = total;
            let place = openCounts[search];
            if ((visitFlags[visit] & OPEN) !== 0) {
                place = 0;
                while (openVisits[first + place] !== index) place++;
            } else {
                visitFlags[visit] |= OPEN;
                openCounts[search]++;
            }
            bubbleUp(first, place, total, index);
        }

        /** Takes the visit with the lowest total from the open list, and closes it. Returns -1 when the list is empty. */
        function popOpen(search: int): number {
            if (openCounts[search] === 0) return -1;
            const first = firsts[search];
            const index = openVisits[first];
            const openCount = --openCounts[search];
            if (openCount > 0) trickleDown(first, openCount);
            visitFlags[first + index] = (visitFlags[first + index] & ~OPEN) | CLOSED;
            return index;
        }

        /** Fills `out` with the nodes from the start to a visit. */
        function traceSearch(out: RefList, search: int, index: int, isSliced = false) {
            const first = firsts[search];
            let length = 0;
            for (let i = index; i !== -1; i = parents[first + i]) length++;
            growRefs(out, length);
            out.length = length;
            const path = out.refs;
            for (let i = index; i !== -1; i = parents[first + i]) {
                path[--length] = isSliced ? visitRefs[first + i] : refs[visitNodes[first + i]];
            }
        }

        /** Like `traceSearch`, filling in the polygons that shortcuts go through. */
        function traceShortcuts(out: RefList, search: int, index: int, filter: QueryFilter, isSliced: boolean) {
            const { ray } = navMeshOf(world).scratch;
            const first = firsts[search];
            const refOf = (visit: number) => (isSliced ? visitRefs[visit] : refs[visitNodes[visit]]);
            const trail: number[] = [];
            for (let i = index; i !== -1; i = parents[first + i]) trail.push(first + i);
            out.length = 0;
            for (let i = trail.length - 1; i >= 0; i--) {
                const node = visitNodes[trail[i]];
                const ref = refOf(trail[i]);
                if (i === 0 || (visitFlags[trail[i - 1]] & PARENT_DETACHED) === 0) {
                    pushRef(out, ref);
                    continue;
                }
                if (ref !== refs[node]) continue;
                vec3.fromBuffer(position, positions, trail[i] * 3);
                vec3.fromBuffer(neighbourPosition, positions, trail[i - 1] * 3);
                castRay(ray, node, position, neighbourPosition, filter, false, -1);
                for (let j = 0; j < ray.path.length; j++) pushRef(out, ray.path.refs[j]);
                // The ray ends on an edge of the next polygon, and can include it already.
                if (out.length > 0 && out.refs[out.length - 1] === refOf(trail[i - 1])) out.length--;
            }
        }

        function firstLinkTo(first: int, to: int): number {
            let link = first;
            while (ends[link] !== to) link++;
            return link;
        }

        /** Moves a visit up from a place in the heap that starts at `first`. */
        function bubbleUp(first: int, place: int, total: number, visit: int) {
            let i = place;
            while (i > 0) {
                const parent = (i - 1) >> 1;
                const parentTotal = openTotals[first + parent];
                if (parentTotal <= total) break;
                openTotals[first + i] = parentTotal;
                openVisits[first + i] = openVisits[first + parent];
                i = parent;
            }
            openTotals[first + i] = total;
            openVisits[first + i] = visit;
        }

        /** Fills the first place of a heap with the visit right after its end, and moves that to where it belongs. */
        function trickleDown(first: int, count: int) {
            const total = openTotals[first + count];
            const visit = openVisits[first + count];
            // The last visit most likely belongs near the bottom. Moving the lesser children up all the way takes more moves than
            // stopping at the right place, but it is faster because it is predictable.
            let i = 0;
            let child = 1;
            while (child + 1 < count) {
                const left = openTotals[first + child];
                const right = openTotals[first + child + 1];
                if (right < left) child++;
                openTotals[first + i] = Math.min(left, right);
                openVisits[first + i] = openVisits[first + child];
                i = child;
                child = i * 2 + 1;
            }
            if (child < count) {
                openTotals[first + i] = openTotals[first + child];
                openVisits[first + i] = openVisits[first + child];
                i = child;
            }
            // Move back up, also past visits with the same total: that is where going down would have stopped.
            while (i > 0) {
                const parent = (i - 1) >> 1;
                const parentTotal = openTotals[first + parent];
                if (parentTotal < total) break;
                openTotals[first + i] = parentTotal;
                openVisits[first + i] = openVisits[first + parent];
                i = parent;
            }
            openTotals[first + i] = total;
            openVisits[first + i] = visit;
        }

        return {
            resetSearch,
            addVisit,
            wasVisited,
            startSearch,
            runSearch,
            runAnyAngle,
            pushOpen,
            popOpen,
            traceSearch,
            traceShortcuts,
        };
    },
);
