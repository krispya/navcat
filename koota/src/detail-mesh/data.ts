import { createRows, f64, i32, u8, u16 } from '../shared/rows';

/** Makes the data of the detail meshes: the triangle mesh of every polygon, and what it takes to build the mesh of one polygon. */
export function createDetailMesh() {
    return {
        /** The triangle mesh with the height detail of the `meshPolys` with the same index. */
        detailMeshes: createRows({
            /** the first `detailVertices`, how many there are, the first `detailTriangles` and how many there are */
            range: [i32, 4],
        }),
        /** The vertices of each mesh start with those of the polygon. */
        detailVertices: createRows({
            /** in world space */
            position: [f64, 3],
        }),
        detailTriangles: createRows({
            /** three vertices of its mesh, and the edge flags */
            corners: [u8, 4],
        }),
        /** The cells around the polygon that gets its detail. */
        heightPatch: {
            /** the first cell in the grid */
            x: 0,
            z: 0,
            width: 0,
            height: 0,
        },
        /**
         * A cell of the patch. There is one more on every side of it, and those are never `UNSET_HEIGHT`, so that spreading the heights
         * stops there.
         */
        patchCells: createRows({
            height: u16,
        }),
        /** Where to continue filling in the patch from. */
        heightSeeds: createRows({
            /** a row of `patchCells` */
            cell: i32,
            /** a row of `openSpans` */
            span: i32,
        }),
        /** The mesh of the polygon that gets its detail: how many rows of `detailPoints`, `outlinePoints`, `draftTriangles` and `draftEdges` it has. */
        detailDraft: {
            pointCount: 0,
            outlineCount: 0,
            triangleCount: 0,
            edgeCount: 0,
        },
        /** A vertex of the mesh, starting with the corners of the polygon. */
        detailPoints: createRows({
            /** from the minimum of the bounds, in world units */
            position: [f64, 3],
            /** the next point on the outline, or -1 */
            after: i32,
        }),
        /** The corners of the polygon and the points on its edges, in order. */
        outlinePoints: createRows({
            /** a `detailPoints` */
            point: i32,
        }),
        /** A triangle of the mesh. */
        draftTriangles: createRows({
            /** three of `detailPoints`, and the edge flags */
            corners: [i32, 4],
            /** What it takes to find the height at a position: the first corner, and the ways to the third and to the second one. */
            corner: [f64, 3],
            toThird: [f64, 3],
            toSecond: [f64, 3],
            /** the dot products of those ways, and the inverse of the denominator */
            dots: [f64, 4],
        }),
        /** An edge while the mesh is triangulated. */
        draftEdges: createRows({
            a: i32,
            b: i32,
            /** the triangles on both sides */
            left: i32,
            right: i32,
        }),
        /** A height sample inside of the polygon. */
        heightSamples: createRows({
            position: [f64, 3],
        }),
        /** A height sample on an edge of the polygon. */
        edgeSamples: createRows({
            position: [f64, 3],
            /** the samples that are needed, in order */
            kept: i32,
        }),
    };
}

export type DetailMesh = ReturnType<typeof createDetailMesh>;
