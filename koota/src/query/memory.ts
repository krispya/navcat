// The memory of searches. A world has it from when it gets a nav mesh, and it grows with the number of nodes.

import type { World } from 'koota';
import { takeRow } from '../nav-mesh/rows';
import { NavMesh } from '../nav-mesh/traits';
import { createRefList } from '../shared/lists';
import { reserve } from '../shared/tables';
import { createRaycastResult } from './raycast';
import { createStraightPath } from './straight-path';
import {
    createMemory,
    Failed,
    InProgress,
    Openings,
    OpenVisits,
    QueryMemory,
    Searches,
    SearchPool,
    SearchState,
    VisitSlots,
    Visits,
} from './traits';

/** The search for queries that are done right away. Its visits are the first rows, so for this one an index is a row. */
export const MAIN_SEARCH = 0;

/** Prepares a world for queries on a new nav mesh. Path searches on the one before fail. */
export function resetQueries(world: World) {
    if (world.has(QueryMemory)) {
        for (const search of world.query(InProgress).toArray()) SearchState.enter(search, Failed);
        return;
    }
    world.add(SearchPool, Searches, Visits, OpenVisits, VisitSlots, Openings);
    const memory = createMemory(world, world.get(NavMesh)!, {
        ray: createRaycastResult(),
        corners: createStraightPath(),
        visited: createRefList(),
        corridor: createRefList(),
    });
    world.add(QueryMemory(memory));
    reserveSearches(memory, 1, 4);
    // The first search is `MAIN_SEARCH`.
    takeRow(memory.pool.searches, memory.searches.nextUnused);
}

/**
 * What a query works with. The nav mesh can have more nodes and links than the last time, so this makes space for searches that visit
 * all of them. That replaces the arrays of the columns, so a query opens the memory before it reads those.
 */
export function openMemory(world: World): QueryMemory {
    const memory = world.get(QueryMemory)!;
    const { navMesh, pool, openings } = memory;
    // A node can be visited from inside its tile, and once for each side of the tile.
    const size = navMesh.rows.nodes.count * 4;
    if (size > pool.size) reserveSearches(memory, pool.count, size);
    // An edge has no more openings than there are links, and a wall on both sides.
    const most = navMesh.rows.links + 2;
    if (most > openings.min.length) reserve(world.get(Openings)!, most);
    return memory;
}

/** Makes space for `count` searches with at least `size` visits each. */
export function reserveSearches(memory: QueryMemory, count: number, size: number) {
    const { navMesh, pool, searches, visits, open, slots } = memory;
    const { world } = navMesh;
    const { count: lastCount, size: lastSize } = pool;
    if (count <= lastCount && size <= lastSize) return;
    pool.count = Math.max(count, lastCount);
    if (size > lastSize) pool.size = Math.max(size, lastSize * 2);
    reserve(world.get(Searches)!, pool.count);
    for (const trait of [Visits, OpenVisits, VisitSlots]) reserve(world.get(trait)!, pool.count * pool.size);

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
