// 2D geometry on the xz plane.
//
// V8 passes a number to a function that it doesn't inline as a new object, and it doesn't remove temporary tuples. So
// small functions take numbers, and larger ones take tuples that the caller already has.
//
// Whether V8 inlines a small function depends on how large its caller is, and on how often the call ran before the caller was
// compiled: a query that runs after another one can be a third slower for it. So the small functions are marked `@inline`, and
// the build writes them into their callers.

import type { Vec3 } from 'math';

/** Where the closest point to `p` lies on the segment from `a` to `b`, from 0 to 1. */
export /* @inline */ function closestT(px: number, pz: number, ax: number, az: number, bx: number, bz: number): number {
    const abx = bx - ax;
    const abz = bz - az;
    const d = abx * abx + abz * abz;
    const t = abx * (px - ax) + abz * (pz - az);
    return Math.max(0, Math.min(1, d > 0 ? t / d : t));
}

/** The squared distance from `p` to the segment from `a` to `b`. */
export /* @inline */ function distanceToSegmentSqr(
    px: number,
    pz: number,
    ax: number,
    az: number,
    bx: number,
    bz: number,
): number {
    const t = closestT(px, pz, ax, az, bx, bz);
    const dx = ax + t * (bx - ax) - px;
    const dz = az + t * (bz - az) - pz;
    return dx * dx + dz * dz;
}

/** Twice the signed area of a triangle, positive when `c` is to the left of `ab`. */
export /* @inline */ function area2(ax: number, az: number, bx: number, bz: number, cx: number, cz: number): number {
    return (cx - ax) * (bz - az) - (bx - ax) * (cz - az);
}

/**
 * Whether two positions are nearly the same: with a tolerance that is relative for large values, and absolute for small ones.
 *
 * Written into the functions that call it. Those are too large for V8 to do that, and a call makes an object of every number.
 */
export /* @inline */ function isSamePoint(ax: number, ay: number, az: number, bx: number, by: number, bz: number): boolean {
    return (
        Math.abs(ax - bx) <= 1e-6 * Math.max(1, Math.abs(ax), Math.abs(bx)) &&
        Math.abs(ay - by) <= 1e-6 * Math.max(1, Math.abs(ay), Math.abs(by)) &&
        Math.abs(az - bz) <= 1e-6 * Math.max(1, Math.abs(az), Math.abs(bz))
    );
}

/** Writes the position between two points to `out`. The points are at `a` and `b` in `points`. */
export /* @inline */ function lerpPoints(out: Vec3, points: Float64Array, a: number, b: number, t: number) {
    const x = points[a];
    const y = points[a + 1];
    const z = points[a + 2];
    out[0] = x + t * (points[b] - x);
    out[1] = y + t * (points[b + 1] - y);
    out[2] = z + t * (points[b + 2] - z);
}

/** `isSamePoint` for tuples. */
export function isSamePosition(a: Vec3, b: Vec3): boolean {
    return isSamePoint(a[0], a[1], a[2], b[0], b[1], b[2]);
}

/**
 * Whether `p` is inside a polygon or on its outline. The polygon has `count` vertices, starting at `first` in `points`.
 *
 * Which edges are next to `p` is hard to predict, so this combines comparisons as numbers instead of branching.
 */
export function pointInPoly(points: Float64Array, first: number, count: number, p: Vec3): boolean {
    const x = p[0];
    const z = p[2];
    const last = first + count * 3;
    let inside = 0;
    let onOutline = 0;
    let xj = points[last - 3];
    let zj = points[last - 1];
    let beforeZj = points[last - 4];
    for (let i = first; i < last; i += 3) {
        const xi = points[i];
        const zi = points[i + 2];
        const side = (zi - zj) * (x - xi) - (xi - xj) * (z - zi);
        const up = +(z >= zj) & +(z < zi);
        const down = +(z > zi) & +(z <= zj);
        const crosses = (up & +(side > 0)) | (down & +(side < 0));
        onOutline |= (up | down) & +(side === 0);
        if (z === zj) {
            // The ray passes through vertex j. Only count it if the outline continues in the same direction.
            inside ^= crosses & +(up !== 0 ? z > beforeZj : z < beforeZj);
            if (z === zi && ((x >= xj && x <= xi) || (x >= xi && x <= xj))) onOutline = 1;
        } else {
            inside ^= crosses;
        }
        beforeZj = zj;
        xj = xi;
        zj = zi;
    }
    return (inside | onOutline) !== 0;
}

/** Whether two convex polygons overlap. */
export function polysOverlap(points: Float64Array, a: number, aCount: number, b: number, bCount: number): boolean {
    return (
        !hasSeparatingEdge(points, a, aCount, a, aCount, b, bCount) && !hasSeparatingEdge(points, b, bCount, a, aCount, b, bCount)
    );
}

function hasSeparatingEdge(
    points: Float64Array,
    edges: number,
    edgeCount: number,
    a: number,
    aCount: number,
    b: number,
    bCount: number,
): boolean {
    const edgesEnd = edges + edgeCount * 3;
    const aEnd = a + aCount * 3;
    const bEnd = b + bCount * 3;
    let px = points[edgesEnd - 3];
    let pz = points[edgesEnd - 1];
    for (let i = edges; i < edgesEnd; i += 3) {
        const x = points[i];
        const z = points[i + 2];
        const nx = z - pz;
        const nz = -(x - px);
        px = x;
        pz = z;
        let aMin = Number.POSITIVE_INFINITY;
        let aMax = Number.NEGATIVE_INFINITY;
        for (let j = a; j < aEnd; j += 3) {
            const d = nx * points[j] + nz * points[j + 2];
            aMin = Math.min(aMin, d);
            aMax = Math.max(aMax, d);
        }
        let bMin = Number.POSITIVE_INFINITY;
        let bMax = Number.NEGATIVE_INFINITY;
        for (let j = b; j < bEnd; j += 3) {
            const d = nx * points[j] + nz * points[j + 2];
            bMin = Math.min(bMin, d);
            bMax = Math.max(bMax, d);
        }
        if (aMin + 1e-4 > bMax || aMax - 1e-4 < bMin) return true;
    }
    return false;
}

export function isFiniteVec3(v: Vec3): boolean {
    // Anything that isn't finite makes the sum of the products NaN.
    return v[0] * 0 + v[1] * 0 + v[2] * 0 === 0;
}
