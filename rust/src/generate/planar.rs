//! Exact 2D predicates on voxel coordinates. Used to join contours and to triangulate them.

pub(crate) type Point = [i32; 2];

#[inline(always)]
pub(crate) fn prev(i: usize, len: usize) -> usize {
    if i > 0 { i - 1 } else { len - 1 }
}

#[inline(always)]
pub(crate) fn next(i: usize, len: usize) -> usize {
    if i + 1 < len { i + 1 } else { 0 }
}

/// Twice the signed area of a triangle.
#[inline(always)]
pub(crate) fn area2(a: Point, b: Point, c: Point) -> i64 {
    let d = |p: i32, q: i32| p as i64 - q as i64;
    d(b[0], a[0]) * d(c[1], a[1]) - d(c[0], a[0]) * d(b[1], a[1])
}

/// Whether `c` is strictly to the left of the line from `a` to `b`.
#[inline(always)]
pub(crate) fn is_left(a: Point, b: Point, c: Point) -> bool {
    area2(a, b, c) < 0
}

#[inline(always)]
pub(crate) fn is_left_or_on(a: Point, b: Point, c: Point) -> bool {
    area2(a, b, c) <= 0
}

/// Whether the segments `ab` and `cd` cross at a point inside both.
#[inline(always)]
pub(crate) fn intersects_properly(a: Point, b: Point, c: Point, d: Point) -> bool {
    let opposite = |p: i64, q: i64| p != 0 && q != 0 && (p < 0) != (q < 0);
    opposite(area2(a, b, c), area2(a, b, d)) && opposite(area2(c, d, a), area2(c, d, b))
}

/// Whether the segments `ab` and `cd` cross or touch.
#[inline(always)]
pub(crate) fn intersects(a: Point, b: Point, c: Point, d: Point) -> bool {
    let (abc, abd) = (area2(a, b, c), area2(a, b, d));
    // Both ends of cd are on the same side of ab.
    if (abc > 0 && abd > 0) || (abc < 0 && abd < 0) {
        return false;
    }
    let (cda, cdb) = (area2(c, d, a), area2(c, d, b));
    if (cda > 0 && cdb > 0) || (cda < 0 && cdb < 0) {
        return false;
    }
    if abc != 0 && abd != 0 && cda != 0 && cdb != 0 {
        return true;
    }
    (abc == 0 && in_range(a, b, c))
        || (abd == 0 && in_range(a, b, d))
        || (cda == 0 && in_range(c, d, a))
        || (cdb == 0 && in_range(c, d, b))
}

/// Whether `c`, which is on the line through `a` and `b`, lies between them.
#[inline(always)]
fn in_range(a: Point, b: Point, c: Point) -> bool {
    let axis = if a[0] != b[0] { 0 } else { 1 };
    (a[axis] <= c[axis] && c[axis] <= b[axis]) || (a[axis] >= c[axis] && c[axis] >= b[axis])
}
