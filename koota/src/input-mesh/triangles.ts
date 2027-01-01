import type { Box3 } from 'math/shapes';
import type { int } from '../shared/integers';
import { resize } from '../shared/rows';
import { type InputMesh, NULL_AREA, WALKABLE_AREA } from './data';

/** The y of the normal of a triangle, which is the cosine of its slope. */
function getSlope(positions: ArrayLike<number>, a: int, b: int, c: int): number {
    const ax = positions[a];
    const ay = positions[a + 1];
    const az = positions[a + 2];
    const abx = positions[b] - ax;
    const aby = positions[b + 1] - ay;
    const abz = positions[b + 2] - az;
    const acx = positions[c] - ax;
    const acy = positions[c + 1] - ay;
    const acz = positions[c + 2] - az;
    const x = aby * acz - abz * acy;
    const y = abz * acx - abx * acz;
    const z = abx * acy - aby * acx;
    const lengthSqr = x * x + y * y + z * z;
    // A triangle without a surface has a normal of zero.
    const scale = lengthSqr > 0 ? 1 / Math.sqrt(lengthSqr) : lengthSqr;
    return y * scale;
}

function getThreshold(slopeAngleDegrees: number): number {
    return Math.cos((slopeAngleDegrees / 180) * Math.PI);
}

/** Sets the area of triangles that aren't steeper than `walkableSlopeAngle` degrees to `WALKABLE_AREA`. */
export function markWalkableTriangles(
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    areas: Uint8Array,
    walkableSlopeAngle: number,
) {
    const threshold = getThreshold(walkableSlopeAngle);
    for (let i = 0; i < areas.length; i++) {
        const slope = getSlope(positions, indices[i * 3] * 3, indices[i * 3 + 1] * 3, indices[i * 3 + 2] * 3);
        if (slope > threshold) areas[i] = WALKABLE_AREA;
    }
}

/** Sets the area of triangles steeper than `walkableSlopeAngle` degrees to `NULL_AREA`. */
export function clearUnwalkableTriangles(
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    areas: Uint8Array,
    walkableSlopeAngle: number,
) {
    const threshold = getThreshold(walkableSlopeAngle);
    for (let i = 0; i < areas.length; i++) {
        const slope = getSlope(positions, indices[i * 3] * 3, indices[i * 3 + 1] * 3, indices[i * 3 + 2] * 3);
        if (slope <= threshold) areas[i] = NULL_AREA;
    }
}

/** Finds out which of the first `count` triangles can be walked on. Returns the areas of all of them. */
export function markTriangles(
    inputMesh: InputMesh,
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    count: number,
    walkableSlopeAngle: number,
): Uint8Array {
    const triangles = inputMesh.inputTriangles;
    resize(triangles, count);
    const areas = triangles.columns.area.subarray(0, count);
    areas.fill(NULL_AREA);
    markWalkableTriangles(positions, indices, areas, walkableSlopeAngle);
    return areas;
}

/** The bounds of every vertex that a triangle uses. */
export function calculateMeshBounds(out: Box3, positions: ArrayLike<number>, indices: ArrayLike<number>): Box3 {
    let minX = Number.POSITIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    let maxZ = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < indices.length; i++) {
        const vertex: int = indices[i] * 3;
        const x = positions[vertex];
        const y = positions[vertex + 1];
        const z = positions[vertex + 2];
        minX = Math.min(minX, x);
        minY = Math.min(minY, y);
        minZ = Math.min(minZ, z);
        maxX = Math.max(maxX, x);
        maxY = Math.max(maxY, y);
        maxZ = Math.max(maxZ, z);
    }
    out[0] = minX;
    out[1] = minY;
    out[2] = minZ;
    out[3] = maxX;
    out[4] = maxY;
    out[5] = maxZ;
    return out;
}
