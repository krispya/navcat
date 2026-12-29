import { system, type World } from 'koota';
import type { Box3 } from 'math/shapes';
import type { int } from '../shared/integers';
import { type ColumnsOf, reserve } from '../shared/tables';
import { MAX_HEIGHT } from './common';
import { Cells, Heightfield, SlotPool, SolidSlots, SolidSpans } from './traits';

/** The highest top of a span. */
export const SPAN_MAX_HEIGHT = 0x1fff;

/** Integers per span in `SolidSlots.span`. */
export const SPAN = 4;
const SPAN_MIN = 1;
const SPAN_MAX = 2;
const SPAN_AREA = 3;
/** The end of a list of spans. There is no span in the first slot. */
const NO_SPAN = 0;

/** How many cells along x and z cover `bounds`. */
export function calculateGridSize(bounds: Box3, cellSize: number): [width: number, height: number] {
    return [Math.floor((bounds[3] - bounds[0]) / cellSize + 0.5), Math.floor((bounds[5] - bounds[2]) / cellSize + 0.5)];
}

/**
 * Initial slots per cell. Reserving space up front lets most scenes reuse the same arrays throughout rasterization.
 */
export const SPANS_PER_CELL = 1.5;

/** Starts an empty heightfield, to rasterize shapes to. Replaces the last one of the world. */
export const createHeightfield = system(
    (world, width: number, height: number, bounds: Box3, cellSize: number, cellHeight: number) => {
        world.upsert(Heightfield, { width, height, bounds, cellSize, cellHeight });
        world.add(Cells, SolidSlots, SlotPool);
        const count = width * height;
        const cells = world.get(Cells)!;
        cells.resize(count + 1);
        cells.columns.slot.fill(NO_SPAN, 0, count);
        reserve(world.get(SolidSlots)!, Math.ceil(count * SPANS_PER_CELL) + 1);
        const pool = world.get(SlotPool)!;
        pool.resize(1);
        pool.columns.end[0] = SPAN;
        pool.columns.unused[0] = NO_SPAN;
    },
);

/**
 * Adds a span to the cell `x + z * width`, and merges it with every span it touches. The higher area wins when the tops are
 * within `mergeThreshold` of each other.
 */
export function addSpan(world: World, cell: number, min: number, max: number, area: number, mergeThreshold: number) {
    const slots = world.get(SolidSlots)!;
    const pool = world.get(SlotPool)!.columns;
    reserve(slots, pool.end[0] / SPAN + 1);
    insertSpan(world.get(Cells)!.columns.slot, slots.columns.span, pool, cell, min, max, area, mergeThreshold);
}

/** Sorts the spans of the heightfield by cell, for the filters. */
export const sortSpans = system((world) => {
    const { width, height } = world.get(Heightfield)!;
    world.add(SolidSpans);
    const spans = world.get(SolidSpans)!;
    // Merged spans leave some slots unused, so there can be fewer in the end.
    spans.resize(world.get(SlotPool)!.columns.end[0] / SPAN);
    const cells = width * height;
    const { slot, solid } = world.get(Cells)!.columns;
    const { span: slots } = world.get(SolidSlots)!.columns;
    const { min, max, ceiling, area } = spans.columns;
    let count = 0;
    for (let cell = 0; cell < cells; cell++) {
        solid[cell] = count;
        let span = slot[cell];
        while (span !== NO_SPAN) {
            const next = slots[span];
            min[count] = slots[span + SPAN_MIN];
            max[count] = slots[span + SPAN_MAX];
            area[count] = slots[span + SPAN_AREA];
            ceiling[count] = next === NO_SPAN ? MAX_HEIGHT : slots[next + SPAN_MIN];
            count++;
            span = next;
        }
    }
    solid[cells] = count;
    spans.resize(count);
});

/** Insert a span after reserving space for it in the slot pool. */
export function insertSpan(
    cells: Int32Array,
    spans: Int32Array,
    pool: ColumnsOf<typeof SlotPool>,
    cell: int,
    min: int,
    max: int,
    area: int,
    mergeThreshold: int,
) {
    const { unused } = pool;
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
            spans[current] = unused[0];
            unused[0] = current;
        }
        current = next;
    }

    if (slot === NO_SPAN) {
        slot = unused[0];
        if (slot === NO_SPAN) {
            slot = pool.end[0];
            pool.end[0] = slot + SPAN;
        } else {
            unused[0] = spans[slot];
        }
    }
    spans[slot] = current;
    spans[slot + SPAN_MIN] = min;
    spans[slot + SPAN_MAX] = max;
    spans[slot + SPAN_AREA] = area;
    if (previous === NO_SPAN) cells[cell] = slot;
    else spans[previous] = slot;
}
