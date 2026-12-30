import { i32, trait, u8, u16 } from 'koota';
import type { Box3 } from 'math/shapes';

/** The outlines of the regions. */
export const ContourSet = trait<{
    bounds: Box3;
    cellSize: number;
    cellHeight: number;
    width: number;
    height: number;
    borderSize: number;
    maxError: number;
}>({
    /** without the border */
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
    width: 0,
    height: 0,
    borderSize: 0,
    /** how far a simplified edge may be from the original one, in voxels */
    maxError: 0,
});

/** The edges of each of the `OpenSpans` that no contour went along yet. There can be more of these than spans. */
export const SpanEdges = trait([
    {
        /** a bit per direction */
        marked: u8(0),
    },
]);

/** The outline of a region, or of a hole in it. */
export const Contours = trait([
    {
        /** its first `ContourVertices` */
        start: i32(0),
        /** how many vertices it has, or 0 for a hole that was joined to the outline of its region */
        count: i32(0),
        /** its first `RawVertices` */
        rawStart: i32(0),
        rawCount: i32(0),
        region: u16(0),
        area: u8(0),
    },
]);

/** A vertex of a simplified contour. */
export const ContourVertices = trait([
    {
        /** x, y and z in voxels, and what is across the edge that starts there */
        point: i32([0, 0, 0, 0]),
    },
]);

/** A vertex of a contour before it is simplified. */
export const RawVertices = trait([
    {
        point: i32([0, 0, 0, 0]),
    },
]);

/** The vertices that a contour keeps when it is simplified, as indices of its raw ones. */
export const OutlineVertices = trait([
    {
        index: i32(0),
        /** the ends of the edges that still have to be split */
        pending: i32(0),
    },
]);
