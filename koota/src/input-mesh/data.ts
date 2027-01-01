import { createRows, f64, i32, u8 } from '../shared/rows';

/** The area of what can't be walked on. */
export const NULL_AREA = 0;
/** The area of what can be walked on, unless it gets another one. */
export const WALKABLE_AREA = 1;

/** Makes the triangles of a scene that a nav mesh is generated for, and the chunks they are sorted into. */
export function createInputMesh() {
    return {
        /** A triangle of the mesh that a nav mesh is generated for. */
        inputTriangles: createRows({
            /** the area that its surface gets */
            area: u8,
        }),
        /** A group of triangles that are near each other on the xz plane, or of other chunks when `count` is 0. */
        chunks: createRows({
            /** the minimum x and z, and the maximum x and z */
            bounds: [f64, 4],
            /** the first of its `chunkTriangles`, and how many there are */
            first: i32,
            count: i32,
            /** where to go on to skip everything below this one */
            next: i32,
        }),
        /** The triangles of the mesh, sorted by chunk. */
        chunkTriangles: createRows({
            /** three vertices of the mesh */
            corners: [i32, 3],
            /** the minimum x and z, and the maximum x and z of each triangle, before they are sorted */
            bounds: [f64, 4],
            /** the triangle that goes there */
            order: i32,
        }),
    };
}

export type InputMesh = ReturnType<typeof createInputMesh>;
