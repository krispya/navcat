import { i32, trait, u8, u16 } from 'koota';
import type { Box3 } from 'math/shapes';

/** The ceiling of a span with nothing above it. */
export const MAX_HEIGHT = 0xffff;

/** The highest top of a span. */
export const SPAN_MAX_HEIGHT = 0x1fff;

/** The grid that shapes are rasterized to. */
export const Heightfield = trait<{ width: number; height: number; bounds: Box3; cellSize: number; cellHeight: number }>({
    /** cells along x */
    width: 0,
    /** cells along z */
    height: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
});

/**
 * A cell of the grid, at `x + z * width`. Cells hold the first of their spans, and end where the spans of the next cell start.
 * There is one more after the last.
 */
export const Cells = trait([
    {
        /** where the lowest span is in `SolidSlots.span`, or 0 */
        slot: i32(0),
        /** the lowest of its `SolidSpans` */
        solid: i32(0),
    },
]);

/** A solid span while shapes are rasterized, as an element of a linked list per cell. The first slot isn't used. */
export const SolidSlots = trait([
    {
        /** where the next span up is, or 0, the bottom, the top and the area */
        span: i32([0, 0, 0, 0]),
    },
]);

/** Which slots are taken. There is one of these. */
export const SlotPool = trait([
    {
        /** the end of the slots that were ever used, as an index into `SolidSlots.span` */
        end: i32(0),
        /** the first of a linked list of slots that aren't used any more, or 0 */
        unused: i32(0),
    },
]);

/** A solid span, sorted by cell and from bottom to top. */
export const SolidSpans = trait([
    {
        min: u16(0),
        max: u16(0),
        /** the bottom of the span above, or `MAX_HEIGHT` */
        ceiling: u16(0),
        area: u8(0),
    },
]);
