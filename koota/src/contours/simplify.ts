import type { int } from '../shared/integers';
import { next } from '../shared/planar';
import { AREA_BORDER, BORDER_VERTEX, isBefore, REGION_MASK, VERTEX, VERTEX_ACROSS } from './vertices';

/**
 * Finds the vertices that are needed for an outline close enough to the original one, as indices of those. The original ones
 * are in `vertices` from the place `first` on. Returns how many the outline has.
 */
export function simplifyContour(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    pending: Int32Array,
    maxError: number,
    maxEdgeLength: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    const end = first + count * VERTEX;
    // Keep the vertices where the region or the area across the edge changes.
    let length = 0;
    let regions = 0;
    for (let v = first; v < end; v += VERTEX) regions |= vertices[v + VERTEX_ACROSS];
    if ((regions & REGION_MASK) !== 0) {
        let across = vertices[first + VERTEX_ACROSS];
        for (let i = 0; i < count; i++) {
            const after = vertices[first + next(i, count) * VERTEX + VERTEX_ACROSS];
            // Written for every vertex and kept for few, because a branch on that is hard to predict.
            outline[length] = i;
            length += +(((across ^ after) & (REGION_MASK | AREA_BORDER)) !== 0);
            across = after;
        }
    }
    if (length === 0) {
        // Start with the lower left and upper right corners.
        let lower = 0;
        let upper = 0;
        for (let i = 1; i < count; i++) {
            if (isBefore(vertices, first + i * VERTEX, first + lower * VERTEX)) lower = i;
            if (isBefore(vertices, first + upper * VERTEX, first + i * VERTEX)) upper = i;
        }
        outline[length++] = lower;
        outline[length++] = upper;
    }

    // Add vertices until every one of the original ones is close enough.
    length = refine(vertices, first, count, outline, length, pending, false, maxError * maxError, wallEdges, areaEdges);
    if (maxEdgeLength === 0 || !(wallEdges || areaEdges)) return length;
    // Split long edges.
    return refine(vertices, first, count, outline, length, pending, true, maxEdgeLength * maxEdgeLength, wallEdges, areaEdges);
}

/**
 * Splits the edges of an outline until none has to be: the long ones in the middle with `isForLength`, where `limit` is the
 * longest that an edge can be, squared. Otherwise at the vertex that is the furthest from the edge, where it is the furthest
 * that a vertex can be, squared. Returns the new number of vertices.
 */
function refine(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    length: int,
    pending: Int32Array,
    isForLength: boolean,
    limit: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    let a = outline[0];
    let left = 0;
    pending[left++] = a;
    for (let k = length - 1; k > 0; k--) pending[left++] = outline[k];
    length = 1;
    while (true) {
        const b = pending[left - 1];
        const middle = isForLength
            ? findMiddle(vertices, first, count, a, b, limit, wallEdges, areaEdges)
            : findFurthest(vertices, first, count, a, b, limit);
        if (middle >= 0) {
            pending[left++] = middle;
            continue;
        }
        if (--left === 0) return length;
        outline[length++] = b;
        a = b;
    }
}

/**
 * The vertex between `a` and `b` that is the furthest from the edge between them, or -1 when all of them are close enough, or
 * when the edge is not to be simplified. The first of several with the same distance wins.
 */
function findFurthest(vertices: Int32Array, first: int, count: int, a: int, b: int, maxDistanceSqr: number): number {
    // Go along the edge in the same direction as for the contour on the other side, to get the same result. Which direction
    // that is is hard to predict, so `a` and `b` are swapped without a branch.
    const isForward = +isBefore(vertices, first + a * VERTEX, first + b * VERTEX);
    const swapped = (a ^ b) & (isForward - 1);
    const from = first + (a ^ swapped) * VERTEX;
    const to = first + (b ^ swapped) * VERTEX;
    const step = isForward * (VERTEX * 2) - VERTEX;
    const end = first + count * VERTEX;
    let i = from + step;
    if (i === end) i = first;
    else if (i < first) i = end - VERTEX;
    // Only simplify edges next to walls or between areas.
    const across = vertices[i + VERTEX_ACROSS];
    if ((across & REGION_MASK) !== 0 && (across & AREA_BORDER) === 0) return -1;

    const x = vertices[from];
    const z = vertices[from + 2];
    const dx = vertices[to] - x;
    const dz = vertices[to + 2] - z;
    const lengthSqr = dx * dx + dz * dz;
    const divisor = lengthSqr > 0 ? lengthSqr : 1;
    let furthest = -1;
    // With the `+`, V8 knows that this is a number from the start, and keeps it as one. Otherwise every new maximum becomes
    // an object.
    let max = +maxDistanceSqr;
    // `a` and `b` can be the same vertex, when the outline has only one.
    while (i !== to) {
        const px = vertices[i];
        const pz = vertices[i + 2];
        const t = Math.max(0, Math.min(1, (dx * (px - x) + dz * (pz - z)) / divisor));
        const ex = x + t * dx - px;
        const ez = z + t * dz - pz;
        const distance = ex * ex + ez * ez;
        if (distance > max) {
            max = distance;
            furthest = i;
        }
        i += step;
        if (i === end) i = first;
        else if (i < first) i = end - VERTEX;
    }
    return furthest === -1 ? -1 : (furthest - first) / VERTEX;
}

/** The vertex in the middle between `a` and `b`, when the edge between them is too long and one of those to split. Or -1. */
function findMiddle(
    vertices: Int32Array,
    first: int,
    count: int,
    a: int,
    b: int,
    maxLengthSqr: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    const across = vertices[first + next(a, count) * VERTEX + VERTEX_ACROSS];
    if (!(wallEdges && (across & REGION_MASK) === 0) && !(areaEdges && (across & AREA_BORDER) !== 0)) return -1;
    const dx = vertices[first + b * VERTEX] - vertices[first + a * VERTEX];
    const dz = vertices[first + b * VERTEX + 2] - vertices[first + a * VERTEX + 2];
    const steps = b < a ? b + count - a : b - a;
    if (dx * dx + dz * dz <= maxLengthSqr || steps <= 1) return -1;
    // Round in the same direction as for the contour on the other side.
    const isForward = isBefore(vertices, first + a * VERTEX, first + b * VERTEX);
    return (a + ((isForward ? steps : steps + 1) >> 1)) % count;
}

/**
 * Removes vertices in the same place as the next one, which would confuse the triangulation. Returns the new number of vertices.
 */
export function removeDuplicates(vertices: Int32Array, first: int, outline: Int32Array, length: int): number {
    for (let k = length - 1; k >= 0; k--) {
        const a = first + outline[k] * VERTEX;
        const b = first + outline[next(k, length)] * VERTEX;
        if (vertices[a] !== vertices[b] || vertices[a + 2] !== vertices[b + 2]) continue;
        outline.copyWithin(k, k + 1, length);
        length--;
    }
    return length;
}

/** Copies the vertices of an outline to `result`, from the place `start` on, without the border of the tile. */
export function copyVertices(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    length: int,
    result: Int32Array,
    start: int,
    borderSize: int,
) {
    for (let k = 0; k < length; k++) {
        const vertex = outline[k];
        const at = first + vertex * VERTEX;
        const after = first + next(vertex, count) * VERTEX;
        const to = start + k * VERTEX;
        result[to] = vertices[at] - borderSize;
        result[to + 1] = vertices[at + 1];
        result[to + 2] = vertices[at + 2] - borderSize;
        // Whether it is on the border comes from the vertex itself, and what is across the edge from the one after it.
        result[to + VERTEX_ACROSS] =
            (vertices[after + VERTEX_ACROSS] & (REGION_MASK | AREA_BORDER)) | (vertices[at + VERTEX_ACROSS] & BORDER_VERTEX);
    }
}

/** Moves `count` vertices from the place `first` on, so that they are without the border of the tile. */
export function removeBorder(vertices: Int32Array, first: int, count: int, borderSize: int) {
    const end = first + count * VERTEX;
    for (let v = first; v < end; v += VERTEX) {
        vertices[v] -= borderSize;
        vertices[v + 2] -= borderSize;
    }
}
