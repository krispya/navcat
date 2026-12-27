import type { World } from 'koota';
import type { int } from '../shared/integers';
import { columnsOf, overTables, reserveRows, rowsOf } from '../shared/tables';
import { NO_VERTEX } from './common';
import { next, previous, turn } from './planar';
import { Merge, MergePoly, MergePolyVertex, MeshVertex } from './traits';

const MIN_POLYS = 1024;

/** Makes space to merge `count` triangles. */
export function reservePolys(world: World, count: number, maxVertices: number) {
    const polys = Math.max(MIN_POLYS, count);
    reserveRows(world, polys, MergePoly);
    reserveRows(world, polys * maxVertices, MergePolyVertex);
    reserveRows(world, polys * 2, Merge);
}

/**
 * Merges triangles into larger convex polygons, along the longest shared edges first.
 *
 * Set the triangles, and call `mergePolys` with how many there are and the most vertices that a polygon can have. It returns the
 * number of rows of `MergePoly`. `onMerge(a, b)` is called when polygon `b` was merged into `a` and replaced by the last one.
 */
export const polyMerger = overTables(
    [MergePoly, MergePolyVertex, MeshVertex],
    ({ vertexCount: counts }, { vertex: polys, merged }, { position: vertices }, world) => {
        // There can be more merges than there is space for, and then this gets new columns.
        let merges = columnsOf(world, Merge);
        let capacity = rowsOf(world, Merge);
        let mergeCount = 0;

        function setTriangle(poly: int, maxVertices: int, a: int, b: int, c: int) {
            const start = poly * maxVertices;
            counts[poly] = 3;
            polys[start] = a;
            polys[start + 1] = b;
            polys[start + 2] = c;
            for (let i = start + 3; i < start + maxVertices; i++) polys[i] = NO_VERTEX;
        }

        function mergePolys(count: int, maxVertices: int, onMerge?: (a: number, b: number) => void): number {
            if (maxVertices <= 3) return count;
            mergeCount = 0;
            for (let a = 0; a < count; a++) {
                for (let b = a + 1; b < count; b++) findMerge(maxVertices, a, b);
            }

            while (mergeCount > 0) {
                const best = findBest();
                const a = merges.a[best];
                const b = merges.b[best];
                const last = count - 1;

                // Go around both polygons, starting after the shared edge.
                let length = 0;
                for (let side = 0; side < 2; side++) {
                    const start = (side === 0 ? a : b) * maxVertices;
                    const vertexCount = counts[side === 0 ? a : b];
                    let i = side === 0 ? merges.edgeA[best] : merges.edgeB[best];
                    for (let k = 1; k < vertexCount; k++) {
                        i = next(i, vertexCount);
                        merged[length++] = polys[start + i];
                    }
                }
                // Loops are faster than the methods of arrays for this few numbers.
                const startA = a * maxVertices;
                const startB = b * maxVertices;
                const startLast = last * maxVertices;
                for (let i = 0; i < maxVertices; i++) polys[startA + i] = i < length ? merged[i] : NO_VERTEX;
                for (let i = 0; i < maxVertices; i++) polys[startB + i] = polys[startLast + i];
                counts[a] = length;
                counts[b] = counts[last];
                count = last;
                onMerge?.(a, b);

                // Only merges with the changed polygons have to be found again.
                removeMerges(a, b, last);
                for (let other = 0; other < count; other++) {
                    if (other === a) continue;
                    findMerge(maxVertices, Math.min(a, other), Math.max(a, other));
                    if (b < count && other !== b) findMerge(maxVertices, Math.min(b, other), Math.max(b, other));
                }
            }
            return count;
        }

        /** The merge along the longest edge, and the one with the first polygons when there are several. */
        function findBest(): number {
            const { lengthSqr, a, b } = merges;
            let best = 0;
            for (let i = 1; i < mergeCount; i++) {
                const difference = lengthSqr[best] - lengthSqr[i] || a[i] - a[best] || b[i] - b[best];
                if (difference < 0) best = i;
            }
            return best;
        }

        /** Removes the merges with one of three polygons. */
        function removeMerges(p: int, q: int, r: int) {
            const { lengthSqr, a, b, edgeA, edgeB } = merges;
            let kept = 0;
            for (let i = 0; i < mergeCount; i++) {
                if (a[i] === p || a[i] === q || a[i] === r || b[i] === p || b[i] === q || b[i] === r) continue;
                lengthSqr[kept] = lengthSqr[i];
                a[kept] = a[i];
                b[kept] = b[i];
                edgeA[kept] = edgeA[i];
                edgeB[kept] = edgeB[i];
                kept++;
            }
            mergeCount = kept;
        }

        /**
         * Adds a merge if two polygons share an edge, and form a convex polygon without it.
         *
         * Written into the loops that call it: it is called for every pair of polygons, and most pairs share no edge.
         */
        /* @inline */ function findMerge(maxVertices: int, a: int, b: int) {
            const countA = counts[a];
            const countB = counts[b];
            if (countA + countB - 2 > maxVertices) return;

            const startA = a * maxVertices;
            const startB = b * maxVertices;
            const lastB = countB - 1;
            const first = polys[startB];
            let edgeA = -1;
            let edgeB = -1;
            for (let i = 0; i < countA; i++) {
                const a0 = polys[startA + i];
                const a1 = polys[startA + next(i, countA)];
                let b0 = first;
                let j = 0;
                for (; j < lastB; j++) {
                    const b1 = polys[startB + j + 1];
                    if (isSameEdge(a0, a1, b0, b1)) break;
                    b0 = b1;
                }
                // The last edge goes back to the first vertex. It is compared after the loop, which then doesn't have to
                // find out where the next vertex is at every step.
                if (j < lastB || isSameEdge(a0, a1, b0, first)) {
                    edgeA = i;
                    edgeB = j;
                }
            }
            if (edgeA !== -1) addMergeAlong(maxVertices, a, b, edgeA, edgeB);
        }

        /** Adds the merge of two polygons along an edge that they share, if they form a convex polygon without it. */
        function addMergeAlong(maxVertices: int, a: int, b: int, edgeA: int, edgeB: int) {
            const countA = counts[a];
            const countB = counts[b];
            const startA = a * maxVertices;
            const startB = b * maxVertices;
            if (!isConvexCorner(startA, countA, edgeA, startB, countB, edgeB)) return;
            if (!isConvexCorner(startB, countB, edgeB, startA, countA, edgeA)) return;

            const p = polys[startA + edgeA] * 3;
            const q = polys[startA + next(edgeA, countA)] * 3;
            const dx = vertices[p] - vertices[q];
            const dz = vertices[p + 2] - vertices[q + 2];
            const lengthSqr = dx * dx + dz * dz;
            if (lengthSqr === 0) return;
            addMerge(lengthSqr, a, b, edgeA, edgeB);
        }

        /** Whether two edges have the same ends. Comparing both ends at once is predictable: hardly any edges are the same. */
        function isSameEdge(a0: int, a1: int, b0: int, b1: int): boolean {
            return ((a0 ^ b1) | (a1 ^ b0)) === 0 || ((a0 ^ b0) | (a1 ^ b1)) === 0;
        }

        function addMerge(lengthSqr: number, a: int, b: int, edgeA: int, edgeB: int) {
            if (mergeCount === capacity) {
                reserveRows(world, mergeCount + 1, Merge);
                merges = columnsOf(world, Merge);
                capacity = rowsOf(world, Merge);
            }
            const merge = mergeCount++;
            merges.lengthSqr[merge] = lengthSqr;
            merges.a[merge] = a;
            merges.b[merge] = b;
            merges.edgeA[merge] = edgeA;
            merges.edgeB[merge] = edgeB;
        }

        /** Whether the corner at the start of a shared edge is convex after merging the polygon at `start` with the one at `other`. */
        function isConvexCorner(start: int, count: int, edge: int, other: int, otherCount: int, otherEdge: int): boolean {
            const u = polys[start + previous(edge, count)] * 3;
            const v = polys[start + edge] * 3;
            const w = polys[other + next(next(otherEdge, otherCount), otherCount)] * 3;
            return turn(vertices[u], vertices[u + 2], vertices[v], vertices[v + 2], vertices[w], vertices[w + 2]) < 0;
        }

        return { setTriangle, mergePolys };
    },
);
