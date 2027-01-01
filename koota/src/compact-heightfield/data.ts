import { box3 } from 'math/shapes';
import { createRows, f64, i32, u8, u16 } from '../shared/rows';

/** Makes a compact heightfield: the open space above the walkable spans of a `Heightfield`. */
export function createCompactHeightfield() {
    return {
        width: 0,
        height: 0,
        bounds: box3.create(),
        cellSize: 0,
        cellHeight: 0,
        walkableHeightVoxels: 0,
        walkableClimbVoxels: 0,
        /** A cell of the grid, like the `cells` of a `Heightfield`. */
        openCells: createRows({
            /** the lowest of its `openSpans` */
            first: i32,
        }),
        /**
         * The open space above a walkable span, sorted by cell and from bottom to top.
         *
         * The first one stands for a missing neighbour. It has no area and no neighbours of its own, so that looking up what is across
         * an edge doesn't need a special case.
         */
        openSpans: createRows({
            /** the height of the floor, in voxels */
            y: u16,
            /** the free space above the floor, at most 255 */
            h: u8,
            area: u8,
            /** the spans that can be reached in every direction, or 0 */
            neighbours: [i32, 4],
        }),
        /** A number about each of the `openSpans`, for any step to use. There can be more of these than spans. */
        spanScratch: createRows({
            /**
             * Whole numbers up to 0xffff, as floating-point numbers because V8 has an instruction for the smallest of two of those.
             */
            value: f64,
        }),
    };
}

export type CompactHeightfield = ReturnType<typeof createCompactHeightfield>;
