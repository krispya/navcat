import { box3 } from 'math/shapes';
import { createRows, i32, u8, u16 } from '../shared/rows';

/** The ceiling of a span with nothing above it. */
export const MAX_HEIGHT = 0xffff;

/** The highest top of a span. */
export const SPAN_MAX_HEIGHT = 0x1fff;

/** Makes the grid that shapes are rasterized to. */
export function createHeightfield() {
    return {
        /** cells along x */
        width: 0,
        /** cells along z */
        height: 0,
        bounds: box3.create(),
        cellSize: 0,
        cellHeight: 0,
        /**
         * A cell of the grid, at `x + z * width`. Cells hold the first of their spans, and end where the spans of the next cell start.
         * There is one more after the last.
         */
        cells: createRows({
            /** where the lowest span is in `solidSlots.span`, or 0 */
            slot: i32,
            /** the lowest of its `solidSpans` */
            solid: i32,
        }),
        /** A solid span while shapes are rasterized, as an element of a linked list per cell. The first slot isn't used. */
        solidSlots: createRows({
            /** where the next span up is, or 0, the bottom, the top and the area */
            span: [i32, 4],
        }),
        /** Which slots are taken. */
        slotPool: {
            /** the end of the slots that were ever used, as an index into `solidSlots.span` */
            end: 0,
            /** the first of a linked list of slots that aren't used any more, or 0 */
            unused: 0,
        },
        /** A solid span, sorted by cell and from bottom to top. */
        solidSpans: createRows({
            min: u16,
            max: u16,
            /** the bottom of the span above, or `MAX_HEIGHT` */
            ceiling: u16,
            area: u8,
        }),
    };
}

export type Heightfield = ReturnType<typeof createHeightfield>;
