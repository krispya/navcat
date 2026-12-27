import type { Columns, Trait, World } from 'koota';
import { columnsOf, reserveRows, rowsOf } from './tables';

/**
 * The columns of a table that gets rows bit by bit. `reserve(count)` returns them with space for `count` rows, and only asks
 * Koota when that is more than there was: looking a table up takes longer than adding a row to it.
 *
 * Nothing else may add rows to the table in the meantime.
 */
export function growingColumns<T extends Trait>(world: World, trait: T) {
    let capacity = rowsOf(world, trait);
    // A table without rows has no columns yet.
    let columns = capacity > 0 ? columnsOf(world, trait) : null;
    return {
        reserve(count: number): Columns<T> {
            if (count > capacity || columns === null) {
                reserveRows(world, Math.max(1, count), trait);
                columns = columnsOf(world, trait);
                capacity = rowsOf(world, trait);
            }
            return columns;
        },
    };
}
