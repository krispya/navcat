import type { World } from 'koota';
import type { int } from '../shared/integers';
import { overTables, reserve } from '../shared/tables';
import { crosses, next, previous, turn } from './planar';
import { PolygonCorners, PolygonTriangles } from './traits';

/** Polygons with fewer corners don't need more space. */
const MIN_CORNERS = 1024;

/** Makes space for a polygon with `count` corners. */
export function reserveCorners(world: World, count: number) {
    world.add(PolygonCorners, PolygonTriangles);
    reserve(world.get(PolygonCorners)!, Math.max(MIN_CORNERS, count));
    reserve(world.get(PolygonTriangles)!, Math.max(MIN_CORNERS, count));
}

/**
 * Triangulates polygons by clipping ears, the ones with the shortest cut first.
 *
 * Add the corners in order, and call `triangulate` with how many there are. It returns how many `PolygonTriangles` there are. That is
 * 2 less than the number of corners, or fewer when the polygon overlaps itself, and then the triangles only cover part of it.
 */
export const triangulator = overTables(
    [PolygonCorners, PolygonTriangles],
    ({ position, index, isEar }, { corners: triangles }) => {
        function addCorner(corner: int, x: int, z: int) {
            position[corner * 2] = x;
            position[corner * 2 + 1] = z;
            index[corner] = corner;
            isEar[corner] = 0;
        }

        function triangulate(count: int): number {
            for (let i = 0; i < count; i++) {
                const i1 = next(i, count);
                isEar[i1] = isDiagonal(count, i, next(i1, count), 1);
            }

            let triangleCount = 0;
            while (count > 3) {
                let i = findShortestEar(count);
                // The contour may touch or overlap itself. Try again with a less strict test.
                if (i === -1) i = findShortestLooseEar(count);
                if (i === -1) return triangleCount;

                let i1 = next(i, count);
                addTriangle(triangleCount++, i, i1, next(i1, count));
                count--;
                for (let k = i1; k < count; k++) {
                    position[k * 2] = position[k * 2 + 2];
                    position[k * 2 + 1] = position[k * 2 + 3];
                    index[k] = index[k + 1];
                    isEar[k] = isEar[k + 1];
                }

                // The two corners next to the ear have new neighbours.
                if (i1 >= count) i1 = 0;
                i = previous(i1, count);
                isEar[i] = isDiagonal(count, previous(i, count), i1, 1);
                isEar[i1] = isDiagonal(count, i, next(i1, count), 1);
            }
            if (count === 3) addTriangle(triangleCount++, 0, 1, 2);
            return triangleCount;
        }

        function addTriangle(triangle: int, a: int, b: int, c: int) {
            triangles[triangle * 3] = index[a];
            triangles[triangle * 3 + 1] = index[b];
            triangles[triangle * 3 + 2] = index[c];
        }

        /** The corner before the ear with the shortest cut, or -1. */
        function findShortestEar(count: int): number {
            let shortest = Number.POSITIVE_INFINITY;
            let best = -1;
            for (let i = 0; i < count; i++) {
                const i1 = next(i, count);
                const length = getDistanceSqr(i, next(i1, count));
                // One test for both, because which corners are ears is hard to predict, and a shorter ear is rare.
                if ((isEar[i1] & +(length < shortest)) !== 0) {
                    shortest = length;
                    best = i;
                }
            }
            return best;
        }

        function findShortestLooseEar(count: int): number {
            let shortest = Number.POSITIVE_INFINITY;
            let best = -1;
            for (let i = 0; i < count; i++) {
                const i2 = next(next(i, count), count);
                if (isDiagonal(count, i, i2, 0) === 0) continue;
                const length = getDistanceSqr(i, next(i2, count));
                if (length < shortest) {
                    shortest = length;
                    best = i;
                }
            }
            return best;
        }

        function getDistanceSqr(a: int, b: int): number {
            const dx = position[b * 2] - position[a * 2];
            const dz = position[b * 2 + 1] - position[a * 2 + 1];
            return dx * dx + dz * dz;
        }

        /**
         * Whether the segment between two corners is inside the polygon: 1 or 0. With `isStrict` 0 instead of 1, it may touch the
         * outline. Numbers, because V8 has to find out what a boolean is at every use.
         */
        function isDiagonal(count: int, a: int, b: int, isStrict: int): number {
            const u = previous(a, count) * 2;
            const w = next(a, count) * 2;
            const px = position[a * 2];
            const pz = position[a * 2 + 1];
            const qx = position[b * 2];
            const qz = position[b * 2 + 1];
            const ux = position[u];
            const uz = position[u + 1];
            const wx = position[w];
            const wz = position[w + 1];

            // Whether `q` is inside the corner at `p`, like `isInCorner`. For a convex corner and for another one, because which
            // one it is is hard to predict.
            const beforeSide = turn(px, pz, qx, qz, ux, uz);
            const afterSide = turn(qx, qz, px, pz, wx, wz);
            const isInConvex = isStrict !== 0 ? +(beforeSide < 0) & +(afterSide < 0) : +(beforeSide <= 0) & +(afterSide <= 0);
            const isInOther = 1 ^ (+(turn(px, pz, qx, qz, wx, wz) <= 0) & +(turn(qx, qz, px, pz, ux, uz) <= 0));
            const isConvex = +(turn(ux, uz, px, pz, wx, wz) <= 0);
            if (((isConvex & isInConvex) | ((isConvex ^ 1) & isInOther)) === 0) return 0;

            let cx = position[count * 2 - 2];
            let cz = position[count * 2 - 1];
            let before = turn(px, pz, qx, qz, cx, cz);
            // Edges that share an end point with the segment don't count, like the ones at its own corners.
            let isSharedBefore = (+(px === cx) & +(pz === cz)) | (+(qx === cx) & +(qz === cz));
            for (let end = 0; end < count; end++) {
                const dx = position[end * 2];
                const dz = position[end * 2 + 1];
                const side = turn(px, pz, qx, qz, dx, dz);
                const isSharedHere = (+(px === dx) & +(pz === dz)) | (+(qx === dx) & +(qz === dz));
                // Most edges are completely on one side of the segment, or share an end point with it. Each of these alone is hard to
                // predict, but nearly every edge is one or the other, so they are tested at once and the rest of the work is rare. The
                // product of two sides is above 0 when both are on the same one, and never too large for a floating-point number.
                if ((+(before * side > 0) | isSharedBefore | isSharedHere) === 0) {
                    const p = turn(cx, cz, dx, dz, px, pz);
                    const q = turn(cx, cz, dx, dz, qx, qz);
                    if (isStrict === 0) {
                        // Like `crossesProperly`.
                        if (before * side < 0 && p * q < 0) return 0;
                    } else if (p * q <= 0) {
                        // Like `crosses`. A crossing, or a point of one on the line through the other.
                        if (before !== 0 && side !== 0 && p !== 0 && q !== 0) return 0;
                        if (touches(a, b, previous(end, count), end)) return 0;
                    }
                }
                before = side;
                cx = dx;
                cz = dz;
                isSharedBefore = isSharedHere;
            }
            return 1;
        }

        /**
         * Whether the segment between the corners `a` and `b` crosses or touches the one between `c` and `d`. With the corners and
         * not their positions, because V8 makes an object of every floating-point number that a function is called with.
         */
        function touches(a: int, b: int, c: int, d: int): boolean {
            return crosses(
                position[a * 2],
                position[a * 2 + 1],
                position[b * 2],
                position[b * 2 + 1],
                position[c * 2],
                position[c * 2 + 1],
                position[d * 2],
                position[d * 2 + 1],
            );
        }

        return { addCorner, triangulate };
    },
);
