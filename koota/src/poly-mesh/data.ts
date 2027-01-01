import { box3 } from 'math/shapes';
import { createRows, f64, i32, u8, u16 } from '../shared/rows';

/** Makes convex polygons that cover the walkable space, in voxels. They start empty. */
export function createPolyMesh() {
    return {
        maxVerticesPerPoly: 0,
        bounds: box3.create(),
        width: 0,
        height: 0,
        cellSize: 0,
        cellHeight: 0,
        borderSize: 0,
        maxEdgeError: 0,
        meshVertices: createRows({
            /** x, y and z */
            position: [i32, 3],
            isOnBorder: u8,
            /** 1 plus the next vertex in the same bucket of `vertexBuckets`, or 0 */
            next: i32,
        }),
        /** Finds vertices by position. */
        vertexBuckets: createRows({
            /** 1 plus the first vertex in it, or 0 */
            first: i32,
        }),
        meshPolys: createRows({
            region: u16,
            area: u8,
            flags: i32,
        }),
        /** The vertices of the polygons: `maxVerticesPerPoly` for every one, and the ones it doesn't use are `NO_VERTEX`. */
        meshPolyVertices: createRows({
            vertex: i32,
        }),
        /** A corner of the polygon that is being triangulated. */
        polygonCorners: createRows({
            /** x and z, whole numbers as floating-point numbers: the triangulation multiplies their differences, which V8 does with those */
            position: [f64, 2],
            /** its index in the polygon */
            index: i32,
            /** whether the triangle with the corners next to it is inside the polygon */
            isEar: u8,
        }),
        /** A triangle of the polygon that is being triangulated. */
        polygonTriangles: createRows({
            corners: [i32, 3],
        }),
        /** A polygon while the triangles of a contour are merged. */
        mergePolys: createRows({
            vertexCount: i32,
        }),
        /** The vertices of each of the `mergePolys`, like `meshPolyVertices`. */
        mergePolyVertices: createRows({
            vertex: i32,
            /** the vertices of the polygon that two others are merged into */
            merged: i32,
        }),
        /** Two polygons that can be merged along an edge. */
        merges: createRows({
            lengthSqr: f64,
            a: i32,
            b: i32,
            /** the shared edge in each of them */
            edgeA: i32,
            edgeB: i32,
        }),
    };
}

export type PolyMesh = ReturnType<typeof createPolyMesh>;
