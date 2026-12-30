import { f64, i32, trait, u8, u16 } from 'koota';

/** The triangle mesh with the height detail of the `MeshPolys` with the same index. */
export const DetailMeshes = trait([
    {
        /** the first `DetailVertices`, how many there are, the first `DetailTriangles` and how many there are */
        range: i32([0, 0, 0, 0]),
    },
]);

/** The vertices of each mesh start with those of the polygon. */
export const DetailVertices = trait([
    {
        /** in world space */
        position: f64([0, 0, 0]),
    },
]);

export const DetailTriangles = trait([
    {
        /** three vertices of its mesh, and the edge flags */
        corners: u8([0, 0, 0, 0]),
    },
]);

/** The cells around the polygon that gets its detail. There is one of these. */
export const HeightPatch = trait([
    {
        /** the first cell in the grid */
        x: i32(0),
        z: i32(0),
        width: i32(0),
        height: i32(0),
    },
]);

/**
 * A cell of the patch. There is one more on every side of it, and those are never `UNSET_HEIGHT`, so that spreading the heights
 * stops there.
 */
export const PatchCells = trait([
    {
        height: u16(0),
    },
]);

/** Where to continue filling in the patch from. */
export const HeightSeeds = trait([
    {
        /** a row of `PatchCells` */
        cell: i32(0),
        /** a row of `OpenSpans` */
        span: i32(0),
    },
]);

/** The mesh of the polygon that gets its detail. There is one of these. */
export const DetailDraft = trait([
    {
        pointCount: i32(0),
        outlineCount: i32(0),
        triangleCount: i32(0),
        edgeCount: i32(0),
    },
]);

/** A vertex of the mesh, starting with the corners of the polygon. */
export const DetailPoints = trait([
    {
        /** from the minimum of the bounds, in world units */
        position: f64([0, 0, 0]),
        /** the next point on the outline, or -1 */
        after: i32(0),
    },
]);

/** The corners of the polygon and the points on its edges, in order. */
export const OutlinePoints = trait([
    {
        /** a `DetailPoints` */
        point: i32(0),
    },
]);

/** A triangle of the mesh. */
export const DraftTriangles = trait([
    {
        /** three of `DetailPoints`, and the edge flags */
        corners: i32([0, 0, 0, 0]),
        /** What it takes to find the height at a position: the first corner, and the ways to the third and to the second one. */
        corner: f64([0, 0, 0]),
        toThird: f64([0, 0, 0]),
        toSecond: f64([0, 0, 0]),
        /** the dot products of those ways, and the inverse of the denominator */
        dots: f64([0, 0, 0, 0]),
    },
]);

/** An edge while the mesh is triangulated. */
export const DraftEdges = trait([
    {
        a: i32(0),
        b: i32(0),
        /** the triangles on both sides */
        left: i32(0),
        right: i32(0),
    },
]);

/** A height sample inside of the polygon. */
export const HeightSamples = trait([
    {
        position: f64([0, 0, 0]),
    },
]);

/** A height sample on an edge of the polygon. */
export const EdgeSamples = trait([
    {
        position: f64([0, 0, 0]),
        /** the samples that are needed, in order */
        kept: i32(0),
    },
]);
