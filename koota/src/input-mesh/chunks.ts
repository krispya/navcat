// Triangles sorted into chunks that are near each other on the xz plane, for finding the triangles in a tile.

import { resize } from '../shared/rows';
import { reserveSort, type SortColumns, sort } from '../shared/sort';
import type { InputMesh } from './data';

/** Numbers per triangle and per chunk in `bounds`. */
export const RECT = 4;

export function countChunks(count: number, trianglesPerChunk: number): number {
    if (count <= trianglesPerChunk) return 1;
    const half = count >> 1;
    return 1 + countChunks(half, trianglesPerChunk) + countChunks(count - half, trianglesPerChunk);
}

/**
 * Writes the chunks for the triangles from `start` to `end` in `chunkTriangles.order` from index `chunk`, and sorts them along the
 * way. Returns the index after the last one.
 */
export function subdivide(
    inputMesh: InputMesh,
    scratch: SortColumns,
    chunk: number,
    start: number,
    end: number,
    trianglesPerChunk: number,
): number {
    const { bounds: rects, order } = inputMesh.chunkTriangles.columns;
    let minX = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let maxZ = Number.NEGATIVE_INFINITY;
    for (let i = start; i < end; i++) {
        const rect = order[i] * RECT;
        minX = Math.min(minX, rects[rect]);
        minZ = Math.min(minZ, rects[rect + 1]);
        maxX = Math.max(maxX, rects[rect + 2]);
        maxZ = Math.max(maxZ, rects[rect + 3]);
    }
    const { bounds, first, count, next } = inputMesh.chunks.columns;
    bounds[chunk * RECT] = minX;
    bounds[chunk * RECT + 1] = minZ;
    bounds[chunk * RECT + 2] = maxX;
    bounds[chunk * RECT + 3] = maxZ;
    first[chunk] = start;
    count[chunk] = end - start <= trianglesPerChunk ? end - start : 0;
    let after = chunk + 1;
    if (count[chunk] === 0) {
        // The order of equal triangles has an effect on the result, so the sort has to be stable.
        sort(scratch, order, start, end, rects, RECT, maxZ - minZ > maxX - minX ? 1 : 0);
        const middle = start + ((end - start) >> 1);
        after = subdivide(inputMesh, scratch, after, start, middle, trianglesPerChunk);
        after = subdivide(inputMesh, scratch, after, middle, end, trianglesPerChunk);
    }
    next[chunk] = after;
    return after;
}

/**
 * Sorts triangles into chunks of up to `trianglesPerChunk`. Afterwards `chunkTriangles.corners` has three vertices per triangle,
 * one chunk after another.
 */
export function buildChunks(
    inputMesh: InputMesh,
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    trianglesPerChunk = 256,
) {
    const count = Math.floor(indices.length / 3);
    const triangles = inputMesh.chunkTriangles;
    resize(triangles, count);
    resize(inputMesh.chunks, count > 0 ? countChunks(count, trianglesPerChunk) : 0);
    const scratch = reserveSort(count);
    const { corners, bounds: rects, order } = triangles.columns;
    for (let t = 0; t < count; t++) {
        const a = indices[t * 3] * 3;
        const b = indices[t * 3 + 1] * 3;
        const c = indices[t * 3 + 2] * 3;
        rects[t * RECT] = Math.min(positions[a], positions[b], positions[c]);
        rects[t * RECT + 1] = Math.min(positions[a + 2], positions[b + 2], positions[c + 2]);
        rects[t * RECT + 2] = Math.max(positions[a], positions[b], positions[c]);
        rects[t * RECT + 3] = Math.max(positions[a + 2], positions[b + 2], positions[c + 2]);
        order[t] = t;
    }
    if (count > 0) subdivide(inputMesh, scratch, 0, 0, count, trianglesPerChunk);
    for (let i = 0; i < count; i++) {
        for (let corner = 0; corner < 3; corner++) corners[i * 3 + corner] = indices[order[i] * 3 + corner];
    }
}

/** Calls `f` with the triangles from `first` to `end`, for every chunk that touches a rectangle on the xz plane. */
export function forEachChunkInRect(
    inputMesh: InputMesh,
    minX: number,
    minZ: number,
    maxX: number,
    maxZ: number,
    f: (first: number, end: number) => void,
) {
    forEachChunk(inputMesh, f, (x0, z0, x1, z1) => minX <= x1 && maxX >= x0 && minZ <= z1 && maxZ >= z0);
}

/** Like `forEachChunkInRect`, for the chunks that a segment from `p` to `q` goes through. */
export function forEachChunkOnSegment(
    inputMesh: InputMesh,
    px: number,
    pz: number,
    qx: number,
    qz: number,
    f: (first: number, end: number) => void,
) {
    const dx = qx - px;
    const dz = qz - pz;
    forEachChunk(inputMesh, f, (minX, minZ, maxX, maxZ) => {
        let min = 0;
        let max = 1;
        if (Math.abs(dx) >= 1e-6) {
            const a = (minX - px) * (1 / dx);
            const b = (maxX - px) * (1 / dx);
            min = Math.max(min, Math.min(a, b));
            max = Math.min(max, Math.max(a, b));
        } else if (px < minX || px > maxX) {
            return false;
        }
        if (Math.abs(dz) >= 1e-6) {
            const a = (minZ - pz) * (1 / dz);
            const b = (maxZ - pz) * (1 / dz);
            min = Math.max(min, Math.min(a, b));
            max = Math.min(max, Math.max(a, b));
        } else if (pz < minZ || pz > maxZ) {
            return false;
        }
        return min <= max;
    });
}

function forEachChunk(
    inputMesh: InputMesh,
    f: (first: number, end: number) => void,
    overlaps: (minX: number, minZ: number, maxX: number, maxZ: number) => boolean,
) {
    const chunks = inputMesh.chunks;
    const { bounds, first, count, next } = chunks.columns;
    let chunk = 0;
    while (chunk < chunks.count) {
        const at = chunk * RECT;
        if (!overlaps(bounds[at], bounds[at + 1], bounds[at + 2], bounds[at + 3])) {
            chunk = next[chunk];
            continue;
        }
        if (count[chunk] > 0) f(first[chunk], first[chunk] + count[chunk]);
        chunk++;
    }
}
