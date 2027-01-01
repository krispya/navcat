// The memory of searches, which grows with the number of nodes.

import type { World } from 'koota';
import { takeRow } from '../nav-mesh/rows';
import { NodesInUse, RowsInUse } from '../nav-mesh/traits';
import { createRows, i32, reserve as reserveRows } from '../shared/rows';
import { reserve } from '../shared/tables';
import { OpenVisits, Searches, SearchesInUse, SearchPool, VisitSlots, Visits } from './traits';

/** The search for queries that are done right away. Its visits are the first rows, so for this one an index is a row. */
export const MAIN_SEARCH = 0;

/** Gives the searches of a world their first rows. The first search is `MAIN_SEARCH`. */
export function prepareSearches(world: World) {
    reserveSearches(world, 1, 4);
    takeRow(world, SearchesInUse, world.get(Searches)!.columns.nextUnused);
}

/**
 * A part of an edge that leads to another tile, ordered along the edge. A query fills and reads them in one go, so every world
 * uses these.
 */
export const openings = createRows({
    /** from 0 to 255 */
    min: i32,
    max: i32,
    /** the node it leads to, or -1 */
    to: i32,
});

/**
 * Makes space for searches that visit every node and link of the nav mesh, which can have more of them than the last time. That
 * replaces the arrays of the columns, so a query does this before it reads those.
 */
export function reserveMemory(world: World) {
    // A node can be visited from inside its tile, and once for each side of the tile.
    const size = world.get(NodesInUse)!.count * 4;
    const pool = world.get(SearchPool)!;
    if (size > pool.size) reserveSearches(world, pool.count, size);
    // An edge has no more openings than there are links, and a wall on both sides.
    const most = world.get(RowsInUse)!.links + 2;
    reserveRows(openings, most);
}

/** Makes space for `count` searches with at least `size` visits each. */
export function reserveSearches(world: World, count: number, size: number) {
    const searches = world.get(Searches)!.columns;
    const visits = world.get(Visits)!.columns;
    const open = world.get(OpenVisits)!.columns;
    const slots = world.get(VisitSlots)!.columns;
    const { count: lastCount, size: lastSize } = world.get(SearchPool)!;
    if (count <= lastCount && size <= lastSize) return;
    const pool = { count: Math.max(count, lastCount), size: size > lastSize ? Math.max(size, lastSize * 2) : lastSize };
    world.set(SearchPool, pool);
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
