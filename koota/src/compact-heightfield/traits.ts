import { f64, i32, trait, u8, u16 } from 'koota';
import type { Box3 } from 'math/shapes';

/** The open space above the walkable spans of a `Heightfield`. */
export const CompactHeightfield = trait<{
    width: number;
    height: number;
    bounds: Box3;
    cellSize: number;
    cellHeight: number;
    walkableHeightVoxels: number;
    walkableClimbVoxels: number;
}>({
    width: 0,
    height: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
    walkableHeightVoxels: 0,
    walkableClimbVoxels: 0,
});

/** A cell of the grid, like `Cells`. */
export const OpenCells = trait([
    {
        /** the lowest of its `OpenSpans` */
        first: i32(0),
    },
]);

/**
 * The open space above a walkable span, sorted by cell and from bottom to top.
 *
 * The first one stands for a missing neighbour. It has no area and no neighbours of its own, so that looking up what is across
 * an edge doesn't need a special case.
 */
export const OpenSpans = trait([
    {
        /** the height of the floor, in voxels */
        y: u16(0),
        /** the free space above the floor, at most 255 */
        h: u8(0),
        area: u8(0),
        /** the spans that can be reached in every direction, or 0 */
        neighbours: i32([0, 0, 0, 0]),
    },
]);

/** A number about each of the `OpenSpans`, for any step to use. There can be more of these than spans. */
export const SpanScratch = trait([
    {
        /**
         * Whole numbers up to 0xffff, as floating-point numbers because V8 has an instruction for the smallest of two of those.
         */
        value: f64(0),
    },
]);
