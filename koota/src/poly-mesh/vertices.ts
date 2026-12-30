/** Marks an unused vertex slot of a polygon. */
export const NO_VERTEX = -1;

/** The number of vertices of the polygon at `start` in `MeshPolyVertices`, before the unused slots. */
export function countVertices(polys: Int32Array, start: number, maxVerticesPerPoly: number): number {
    let count = maxVerticesPerPoly;
    while (count > 0 && polys[start + count - 1] === NO_VERTEX) count--;
    return count;
}
