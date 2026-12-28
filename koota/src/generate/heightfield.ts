import type { World } from 'koota';
import type { Box3 } from 'math/shapes';
import type { int } from '../shared/integers';
import { overTables, reserve } from '../shared/tables';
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
 * Spans per cell that there is space for from the start. Most scenes need fewer. Tables that grow get new columns, and then the
 * loops over them are compiled again.
 */
export const SPANS_PER_CELL = 1.5;

/** Starts an empty heightfield, to rasterize shapes to. Replaces the last one of the world. */
export function createHeightfield(
    world: World,
    width: number,
    height: number,
    bounds: Box3,
    cellSize: number,
    cellHeight: number,
) {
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
}

/**
 * Adds a span to the cell `x + z * width`, and merges it with every span it touches. The higher area wins when the tops are
 * within `mergeThreshold` of each other.
 */
export function addSpan(world: World, cell: number, min: number, max: number, area: number, mergeThreshold: number) {
    reserveSpans(world, 1);
    solidLoops(world).addSpan(cell, min, max, area, mergeThreshold);
}

/** Makes space for `count` more spans, for loops that add them with `spanAdder`. Those have to be made after this. */
export function reserveSpans(world: World, count: number) {
    reserve(world.get(SolidSlots)!, world.get(SlotPool)!.columns.end[0] / SPAN + count);
}

/** Sorts the spans of the heightfield by cell, for the filters. */
export function sortSpans(world: World) {
    const { width, height } = world.get(Heightfield)!;
    world.add(SolidSpans);
    const spans = world.get(SolidSpans)!;
    // Merged spans leave some slots unused, so there can be fewer in the end.
    spans.resize(world.get(SlotPool)!.columns.end[0] / SPAN);
    const copyRow = sortLoops(world);
    let count = 0;
    for (let z = 0; z < height; z++) count = copyRow(z * width, (z + 1) * width, count);
    world.get(Cells)!.columns.solid[width * height] = count;
    spans.resize(count);
}

/** Returns the function that adds a span to the heightfield, without checking that there is space for it. */
export function spanAdder(world: World): SolidLoops['addSpan'] {
    return solidLoops(world).addSpan;
}

type SolidLoops = { addSpan: (cell: number, min: number, max: number, area: number, mergeThreshold: number) => void };

const solidLoops = overTables([Cells, SolidSlots, SlotPool], ({ slot: cells }, { span: solid }, { end, unused }): SolidLoops => {
    /** Adds a span without checking that there is space for it. */
    function addSpan(cell: int, min: int, max: int, area: int, mergeThreshold: int) {
        // A local variable takes less bytecode than one of the enclosing function, and V8 only inlines this into the loops
        // that call it while it is small.
        const spans = solid;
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

        if (slot === NO_SPAN) slot = allocate();
        spans[slot] = current;
        spans[slot + SPAN_MIN] = min;
        spans[slot + SPAN_MAX] = max;
        spans[slot + SPAN_AREA] = area;
        if (previous === NO_SPAN) cells[cell] = slot;
        else spans[previous] = slot;
    }
    // A function of its own, because V8 only inlines `addSpan` into the loops that call it while it is small.
    function allocate(): number {
        let slot = unused[0];
        if (slot !== NO_SPAN) {
            unused[0] = solid[slot];
        } else {
            slot = end[0];
            end[0] = slot + SPAN;
        }
        return slot;
    }
    return { addSpan };
});

const sortLoops = overTables([Cells, SolidSlots, SolidSpans], ({ slot, solid }, { span: slots }, { min, max, ceiling, area }) => {
    /** Appends the spans of the cells of a row to the `count` sorted ones. Returns the new count. */
    return function copyRow(firstCell: int, lastCell: int, count: int): number {
        for (let cell = firstCell; cell < lastCell; cell++) {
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
        return count;
    };
});
