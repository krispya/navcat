// Exact 2D predicates on voxel coordinates, to join contours and to triangulate them.

export function previous(i: number, length: number): number {
    return i > 0 ? i - 1 : length - 1;
}

export function next(i: number, length: number): number {
    // Short loops end at a different place every time, so this does without a branch.
    return (i + 1) & -+(i + 1 < length);
}

/** Twice the signed area of a triangle. Negative when `c` is to the left of the line from `a` to `b`. */
export function turn(ax: number, az: number, bx: number, bz: number, cx: number, cz: number): number {
    return (bx - ax) * (cz - az) - (cx - ax) * (bz - az);
}

/** Whether the segments `ab` and `cd` cross at a point inside both. */
export function crossesProperly(
    ax: number,
    az: number,
    bx: number,
    bz: number,
    cx: number,
    cz: number,
    dx: number,
    dz: number,
): boolean {
    const c = turn(ax, az, bx, bz, cx, cz);
    const d = turn(ax, az, bx, bz, dx, dz);
    if (!((c < 0 && d > 0) || (c > 0 && d < 0))) return false;
    const a = turn(cx, cz, dx, dz, ax, az);
    const b = turn(cx, cz, dx, dz, bx, bz);
    return (a < 0 && b > 0) || (a > 0 && b < 0);
}

/** Whether the segments `ab` and `cd` cross or touch. */
export function crosses(ax: number, az: number, bx: number, bz: number, cx: number, cz: number, dx: number, dz: number): boolean {
    const c = turn(ax, az, bx, bz, cx, cz);
    const d = turn(ax, az, bx, bz, dx, dz);
    // Both ends of cd are on the same side of ab.
    if ((c > 0 && d > 0) || (c < 0 && d < 0)) return false;
    const a = turn(cx, cz, dx, dz, ax, az);
    const b = turn(cx, cz, dx, dz, bx, bz);
    if ((a > 0 && b > 0) || (a < 0 && b < 0)) return false;
    if (c !== 0 && d !== 0 && a !== 0 && b !== 0) return true;
    return (
        (c === 0 && isBetween(ax, az, bx, bz, cx, cz)) ||
        (d === 0 && isBetween(ax, az, bx, bz, dx, dz)) ||
        (a === 0 && isBetween(cx, cz, dx, dz, ax, az)) ||
        (b === 0 && isBetween(cx, cz, dx, dz, bx, bz))
    );
}

/** Whether `c`, which is on the line through `a` and `b`, lies between them. */
function isBetween(ax: number, az: number, bx: number, bz: number, cx: number, cz: number): boolean {
    if (ax !== bx) return (ax <= cx && cx <= bx) || (ax >= cx && cx >= bx);
    return (az <= cz && cz <= bz) || (az >= cz && cz >= bz);
}

/**
 * Whether `p` is inside the corner of a polygon at `v`, which comes after `u` and before `w`. With `isStrict`, not when it is
 * on one of the edges of a convex corner.
 */
export function isInCorner(
    ux: number,
    uz: number,
    vx: number,
    vz: number,
    wx: number,
    wz: number,
    px: number,
    pz: number,
    isStrict: boolean,
): boolean {
    const beforeSide = turn(vx, vz, px, pz, ux, uz);
    const afterSide = turn(px, pz, vx, vz, wx, wz);
    if (turn(ux, uz, vx, vz, wx, wz) <= 0) {
        return isStrict ? beforeSide < 0 && afterSide < 0 : beforeSide <= 0 && afterSide <= 0;
    }
    return !(turn(vx, vz, px, pz, wx, wz) <= 0 && turn(px, pz, vx, vz, ux, uz) <= 0);
}
