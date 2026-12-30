import type { World } from 'koota';
import type { int } from '../shared/integers';
import { Contours, ContourVertices } from './traits';

/** Integers per vertex of a contour: x, y and z in voxels, and what is across the edge that starts there. */
export const VERTEX = 4;
export const VERTEX_ACROSS = 3;
/** the region across the edge, in `VERTEX_ACROSS` */
export const REGION_MASK = 0xffff;
/** marks a vertex on the border of the tile */
export const BORDER_VERTEX = 0x10000;
/** marks an edge between two areas */
export const AREA_BORDER = 0x20000;

/** Whether the vertex at `a` in an array comes before the one at `b` when sorted by x, then z. */
export function isBefore(vertices: Int32Array, a: int, b: int): boolean {
    const dx = vertices[b] - vertices[a];
    return dx > 0 || (dx === 0 && vertices[b + 2] > vertices[a + 2]);
}

/** The vertices of a contour, as a view of the column. */
export function getVertices(world: World, contour: number): Int32Array {
    const { start, count } = world.get(Contours)!.columns;
    const { point } = world.get(ContourVertices)!.columns;
    return point.subarray(start[contour] * VERTEX, (start[contour] + count[contour]) * VERTEX);
}
