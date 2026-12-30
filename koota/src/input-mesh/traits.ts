import { f64, i32, trait, u8 } from 'koota';

/** The area of what can't be walked on. */
export const NULL_AREA = 0;
/** The area of what can be walked on, unless it gets another one. */
export const WALKABLE_AREA = 1;

/** A triangle of the mesh that a nav mesh is generated for. */
export const InputTriangles = trait([
    {
        /** the area that its surface gets */
        area: u8(0),
    },
]);

/** A group of triangles that are near each other on the xz plane, or of other chunks when `count` is 0. */
export const Chunks = trait([
    {
        /** the minimum x and z, and the maximum x and z */
        bounds: f64([0, 0, 0, 0]),
        /** the first `ChunkTriangles`, and how many there are */
        first: i32(0),
        count: i32(0),
        /** where to go on to skip everything below this one */
        next: i32(0),
    },
]);

/** The triangles of the mesh, sorted by chunk. */
export const ChunkTriangles = trait([
    {
        /** three vertices of the mesh */
        corners: i32([0, 0, 0]),
        /** the minimum x and z, and the maximum x and z of each triangle, before they are sorted */
        bounds: f64([0, 0, 0, 0]),
        /** the triangle that goes there */
        order: i32(0),
    },
]);
