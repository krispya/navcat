import { box3 } from 'math/shapes';
import { createRows, i32, u8, u16 } from '../shared/rows';

/** The outlines of the regions. */
export function createContourSet() {
    return {
        /** without the border */
        bounds: box3.create(),
        cellSize: 0,
        cellHeight: 0,
        width: 0,
        height: 0,
        borderSize: 0,
        /** how far a simplified edge may be from the original one, in voxels */
        maxError: 0,
        /** The edges of each open span of the compact heightfield that no contour went along yet. There can be more than spans. */
        spanEdges: createRows({
            /** a bit per direction */
            marked: u8,
        }),
        /** The outline of a region, or of a hole in it. */
        contours: createRows({
            /** its first of the `contourVertices` */
            start: i32,
            /** how many vertices it has, or 0 for a hole that was joined to the outline of its region */
            count: i32,
            /** its first of the `rawVertices` */
            rawStart: i32,
            rawCount: i32,
            region: u16,
            area: u8,
        }),
        /** A vertex of a simplified contour. */
        contourVertices: createRows({
            /** x, y and z in voxels, and what is across the edge that starts there */
            point: [i32, 4],
        }),
        /** A vertex of a contour before it is simplified. */
        rawVertices: createRows({
            point: [i32, 4],
        }),
        /** The vertices that a contour keeps when it is simplified, as indices of its raw ones. */
        outlineVertices: createRows({
            index: i32,
            /** the ends of the edges that still have to be split */
            pending: i32,
        }),
    };
}

export type ContourSet = ReturnType<typeof createContourSet>;
