// The spans of a heightfield while shapes are added, as a linked list for each cell.

import type { int } from '../shared/integers';
import { reserve } from '../shared/rows';
import type { Heightfield } from './data';

/** Integers per span in `solidSlots.span`. */
export const SPAN = 4;
export const SPAN_MIN = 1;
export const SPAN_MAX = 2;
export const SPAN_AREA = 3;
/** The end of a list of spans. There is no span in the first slot. */
export const NO_SPAN = 0;

/**
 * Adds a span to the cell `x + z * width`, and merges it with every span it touches. The higher area wins when the tops are
 * within `mergeThreshold` of each other.
 */
export function addSpan(heightfield: Heightfield, cell: number, min: number, max: number, area: number, mergeThreshold: number) {
    const slots = heightfield.solidSlots;
    const pool = heightfield.slotPool;
    reserve(slots, pool.end / SPAN + 1);
    insertSpan(heightfield.cells.columns.slot, slots.columns.span, pool, cell, min, max, area, mergeThreshold);
}

/** Insert a span after reserving space for it. Changes `pool`. */
export function insertSpan(
    cells: Int32Array,
    spans: Int32Array,
    pool: Heightfield['slotPool'],
    cell: int,
    min: int,
    max: int,
    area: int,
    mergeThreshold: int,
) {
    let previous = NO_SPAN;
    let current = cells[cell];

    // Skip the spans below the new one.
    while (current !== NO_SPAN && spans[current + SPAN_MAX] < min) {
        previous = current;
        current = spans[current];
    }

    // Absorb the spans it touches, reusing the slot of the first.
    let slot = NO_SPAN;
    while (current !== NO_SPAN && spans[current + SPAN_MIN] <= max) {
        const top = spans[current + SPAN_MAX];
        if (spans[current + SPAN_MIN] < min) min = spans[current + SPAN_MIN];
        if (top > max) max = top;
        if (max - top <= mergeThreshold && spans[current + SPAN_AREA] > area) area = spans[current + SPAN_AREA];
        const next = spans[current];
        if (slot === NO_SPAN) {
            slot = current;
        } else {
            spans[current] = pool.unused;
            pool.unused = current;
        }
        current = next;
    }

    if (slot === NO_SPAN) {
        slot = pool.unused;
        if (slot === NO_SPAN) {
            slot = pool.end;
            pool.end = slot + SPAN;
        } else {
            pool.unused = spans[slot];
        }
    }
    spans[slot] = current;
    spans[slot + SPAN_MIN] = min;
    spans[slot + SPAN_MAX] = max;
    spans[slot + SPAN_AREA] = area;
    if (previous === NO_SPAN) cells[cell] = slot;
    else spans[previous] = slot;
}
