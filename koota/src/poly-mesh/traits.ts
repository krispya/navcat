import { f64, i32, trait, u8, u16 } from 'koota';
import type { Box3 } from 'math/shapes';

/** Convex polygons that cover the walkable space, in voxels. */
export const PolyMesh = trait<{
    maxVerticesPerPoly: number;
    bounds: Box3;
    width: number;
    height: number;
    cellSize: number;
    cellHeight: number;
    borderSize: number;
    maxEdgeError: number;
}>({
    maxVerticesPerPoly: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    width: 0,
    height: 0,
    cellSize: 0,
    cellHeight: 0,
    borderSize: 0,
    maxEdgeError: 0,
});

export const MeshVertices = trait([
    {
        /** x, y and z */
        position: i32([0, 0, 0]),
        isOnBorder: u8(0),
        /** 1 plus the next vertex in the same `VertexBuckets`, or 0 */
        next: i32(0),
    },
]);

/** Finds vertices by position. */
export const VertexBuckets = trait([
    {
        /** 1 plus the first vertex in it, or 0 */
        first: i32(0),
    },
]);

export const MeshPolys = trait([
    {
        region: u16(0),
        area: u8(0),
        flags: i32(0),
    },
]);

/** The vertices of the polygons: `maxVerticesPerPoly` for every one, and the ones it doesn't use are `NO_VERTEX`. */
export const MeshPolyVertices = trait([
    {
        vertex: i32(0),
    },
]);

/** A corner of the polygon that is being triangulated. */
export const PolygonCorners = trait([
    {
        /** x and z, whole numbers as floating-point numbers: the triangulation multiplies their differences, which V8 does with those */
        position: f64([0, 0]),
        /** its index in the polygon */
        index: i32(0),
        /** whether the triangle with the corners next to it is inside the polygon */
        isEar: u8(0),
    },
]);

/** A triangle of the polygon that is being triangulated. */
export const PolygonTriangles = trait([
    {
        corners: i32([0, 0, 0]),
    },
]);

/** A polygon while the triangles of a contour are merged. */
export const MergePolys = trait([
    {
        vertexCount: i32(0),
    },
]);

/** The vertices of each `MergePolys`, like `MeshPolyVertices`. */
export const MergePolyVertices = trait([
    {
        vertex: i32(0),
        /** the vertices of the polygon that two others are merged into */
        merged: i32(0),
    },
]);

/** Two polygons that can be merged along an edge. */
export const Merges = trait([
    {
        lengthSqr: f64(0),
        a: i32(0),
        b: i32(0),
        /** the shared edge in each of them */
        edgeA: i32(0),
        edgeB: i32(0),
    },
]);
