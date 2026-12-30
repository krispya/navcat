// The rows of tables whose data belongs to entities.
//
// Koota moves the last row of a table to the gap when an entity is destroyed. Here others point to the rows, like a link to the polygon
// it leads to, so rows stay where they are and get used again. The entity is what the rest of an app holds on to, and it knows
// its row.

import type { Trait, World } from 'koota';

/** A world trait that says which rows of a table are in use, like `NodesInUse`. */
export type RowUse = Trait<{ count: number; unused: number }>;

/**
 * Takes the row that was released last, or a new one. There has to be space for it. `nextUnused` is a column with 1 plus the row that was
 * released before this one, or 0.
 */
export function takeRow(world: World, InUse: RowUse, nextUnused: Int32Array): number {
    const { count, unused } = world.get(InUse)!;
    if (unused === 0) {
        world.set(InUse, { count: count + 1 });
        return count;
    }
    world.set(InUse, { unused: nextUnused[unused - 1] });
    return unused - 1;
}

export function releaseRow(world: World, InUse: RowUse, nextUnused: Int32Array, row: number) {
    nextUnused[row] = world.get(InUse)!.unused;
    world.set(InUse, { unused: row + 1 });
}
