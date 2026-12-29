import type { ResizableTable, Trait, TraitRecord } from 'koota';

/** The columns of a table stored as a trait. */
export type ColumnsOf<T extends Trait> = TraitRecord<T> extends ResizableTable<infer C> ? C : never;

/**
 * Grow a scratch table to hold at least `count` rows, doubling its size to leave space for later writes.
 * Returns true if the table grew and its arrays may have changed.
 */
export function reserve(table: ResizableTable, count: number): boolean {
    if (table.count >= count) return false;
    table.resize(Math.max(count, table.count * 2));
    return true;
}
