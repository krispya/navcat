// Rasterizes solid shapes straight into a heightfield, without triangulating them.

import { system, type World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { addSpan, SPAN_MAX_HEIGHT } from './heightfield';
import { recordTime } from './logs';
import { Heightfield } from './traits';

const EPSILON = 0.00001;

/** A column of the grid, and the part of it that is inside of a shape. */
type Column = {
    minX: number;
    minZ: number;
    maxX: number;
    maxZ: number;
    /** where vertical rays start */
    baseY: number;
    bottom: number;
    top: number;
    /** the corners at `baseY`, in the order (min, min), (max, min), (max, max), (min, max) */
    corners: Vec3[];
};

function createColumn(): Column {
    const corners = Array.from({ length: 4 }, (): Vec3 => [0, 0, 0]);
    return { minX: 0, minZ: 0, maxX: 0, maxZ: 0, baseY: 0, bottom: 0, top: 0, corners };
}

/** Moves a column to another cell. Nothing of it is inside of the shape yet. */
function moveColumn(column: Column, minX: number, minZ: number, size: number, baseY: number) {
    column.minX = minX;
    column.minZ = minZ;
    column.maxX = minX + size;
    column.maxZ = minZ + size;
    column.baseY = baseY;
    column.bottom = Number.POSITIVE_INFINITY;
    column.top = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < 4; i++) {
        const corner = column.corners[i];
        corner[0] = i === 1 || i === 2 ? column.maxX : column.minX;
        corner[1] = baseY;
        corner[2] = i >= 2 ? column.maxZ : column.minZ;
    }
}

/** Grows the inside to include a height. */
function include(column: Column, y: number) {
    column.bottom = Math.min(column.bottom, y);
    column.top = Math.max(column.top, y);
}

function clampX(column: Column, x: number): number {
    return Math.max(column.minX, Math.min(column.maxX, x));
}

function clampZ(column: Column, z: number): number {
    return Math.max(column.minZ, Math.min(column.maxZ, z));
}

/** Includes the points where a segment crosses the sides of the column. */
function includeCrossings(column: Column, a: Vec3, b: Vec3) {
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const dz = b[2] - a[2];
    if (Math.abs(dx) > EPSILON) {
        for (let side = 0; side < 2; side++) {
            const x = side === 0 ? column.minX : column.maxX;
            if (!isBetween(x, a[0], a[0] + dx)) continue;
            const t = (x - a[0]) / dx;
            const z = a[2] + dz * t;
            if (z >= column.minZ && z <= column.maxZ) include(column, a[1] + dy * t);
        }
    }
    if (Math.abs(dz) > EPSILON) {
        for (let side = 0; side < 2; side++) {
            const z = side === 0 ? column.minZ : column.maxZ;
            if (!isBetween(z, a[2], a[2] + dz)) continue;
            const t = (z - a[2]) / dz;
            const x = a[0] + dx * t;
            if (x >= column.minX && x <= column.maxX) include(column, a[1] + dy * t);
        }
    }
}

function isBetween(value: number, a: number, b: number): boolean {
    return (a < value && b > value) || (a > value && b < value);
}

/** Adds a span to every column within `bounds` that `intersect` finds a part inside of the shape for. */
function rasterizeShape(world: World, bounds: Box3, area: number, mergeThreshold: number, intersect: (column: Column) => void) {
    const { bounds: b, cellSize, cellHeight, width, height } = world.get(Heightfield)!;
    const minX = Math.max(bounds[0], b[0]);
    const minZ = Math.max(bounds[2], b[2]);
    const maxX = Math.min(bounds[3], b[3]);
    const maxZ = Math.min(bounds[5], b[5]);
    if (maxX <= minX || maxZ <= minZ || bounds[4] <= bounds[1] || bounds[1] > b[4] || bounds[4] < b[1]) return;

    const inverseCellSize = 1 / cellSize;
    const inverseCellHeight = 1 / cellHeight;
    const x0 = Math.floor((minX - b[0]) * inverseCellSize);
    const z0 = Math.floor((minZ - b[2]) * inverseCellSize);
    const x1 = Math.min(width - 1, Math.floor((maxX - b[0]) * inverseCellSize));
    const z1 = Math.min(height - 1, Math.floor((maxZ - b[2]) * inverseCellSize));
    const column = createColumn();
    for (let x = x0; x <= x1; x++) {
        for (let z = z0; z <= z1; z++) {
            moveColumn(column, x * cellSize + b[0], z * cellSize + b[2], cellSize, b[1]);
            intersect(column);
            // Skip parts of the shape below the heightfield.
            if (column.bottom > column.top || column.top < b[1]) continue;
            let min = Math.floor((column.bottom - b[1]) * inverseCellHeight);
            let max = Math.ceil((column.top - b[1]) * inverseCellHeight);
            if (min === max) continue;
            min = Math.max(0, Math.min(SPAN_MAX_HEIGHT, min));
            max = Math.max(min + 1, Math.min(SPAN_MAX_HEIGHT, max));
            addSpan(world, x + z * width, min, max, area, mergeThreshold);
        }
    }
}

export const rasterizeSphere = system((world, center: Vec3, radius: number, area: number, mergeThreshold: number) => {
    recordTime(world, 'rasterize sphere', () => {
        const bounds = getCapsuleBounds(center, center, radius);
        rasterizeShape(world, bounds, area, mergeThreshold, (column) => intersectSphere(column, center, radius * radius));
    });
});

export const rasterizeCapsule = system((world, start: Vec3, end: Vec3, radius: number, area: number, mergeThreshold: number) => {
    recordTime(world, 'rasterize capsule', () => {
        const side = createCylinderSide(start, end, radius);
        rasterizeShape(world, getCapsuleBounds(start, end, radius), area, mergeThreshold, (column) => {
            intersectSphere(column, start, radius * radius);
            intersectSphere(column, end, radius * radius);
            intersectSlabs(column, side);
        });
    });
});

export const rasterizeCylinder = system((world, start: Vec3, end: Vec3, radius: number, area: number, mergeThreshold: number) => {
    recordTime(world, 'rasterize cylinder', () => {
        const side = createCylinderSide(start, end, radius);
        const { axis } = side;
        /** the corners of the column, moved along y to the plane of a cap */
        const rectangle = Array.from({ length: 4 }, (): Vec3 => [0, 0, 0]);
        rasterizeShape(world, getCapsuleBounds(start, end, radius), area, mergeThreshold, (column) => {
            intersectSide(column, side, clampX(column, start[0]), clampZ(column, start[2]));
            intersectSide(column, side, clampX(column, end[0]), clampZ(column, end[2]));
            intersectSlabs(column, side);

            // A horizontal cylinder has vertical caps, which no vertical ray hits.
            if (axis[1] * axis[1] <= EPSILON) return;
            for (let cap = 0; cap < 2; cap++) {
                const center = cap === 0 ? start : end;
                const d = dot(axis, center);
                for (let i = 0; i < 4; i++) {
                    const corner = column.corners[i];
                    rectangle[i][0] = corner[0];
                    rectangle[i][1] = corner[1] + (d - dot(axis, corner)) / axis[1];
                    rectangle[i][2] = corner[2];
                }
                for (let i = 0; i < 4; i++)
                    intersectCapEdge(column, center, radius * radius, rectangle[i], rectangle[(i + 1) & 3]);
            }
        });
    });
});

/** Pairs of corners of a box that differ in one half edge. */
const BOX_EDGES = [
    [0, 1],
    [0, 2],
    [0, 4],
    [1, 3],
    [1, 5],
    [2, 3],
    [2, 6],
    [3, 7],
    [4, 5],
    [4, 6],
    [5, 7],
    [6, 7],
];

/** Rasterizes a box given by its center and the vectors from the center to three of its faces. */
export const rasterizeBox = system(
    (world, center: Vec3, halfEdges: readonly [Vec3, Vec3, Vec3], area: number, mergeThreshold: number) => {
        recordTime(world, 'rasterize box', () => {
            const corners = Array.from(
                { length: 8 },
                (_, i) =>
                    center.map((c, axis) =>
                        halfEdges.reduce((sum, edge, bit) => sum + (i & (1 << bit) ? 1 : -1) * edge[axis], c),
                    ) as Vec3,
            );
            const planes = Array.from({ length: 6 }, (_, i) => {
                const edge = halfEdges[i % 3];
                const sign = i < 3 ? -1 : 1;
                const inverseLength = 1 / Math.sqrt(dot(edge, edge));
                const normal = edge.map((v) => sign * (v * inverseLength)) as Vec3;
                return createPlane(normal, corners[i < 3 ? 0 : 7]);
            });
            rasterizeShape(world, getPointsBounds(corners), area, mergeThreshold, (column) => {
                for (const c of corners) {
                    const isInside = c[0] >= column.minX && c[0] < column.maxX && c[2] >= column.minZ && c[2] < column.maxZ;
                    if (isInside) include(column, c[1]);
                }
                // Vertical rays from the corners of the column.
                for (const p of column.corners) {
                    for (const plane of planes) {
                        if (Math.abs(plane[1]) <= EPSILON) continue;
                        const y = p[1] + (plane[3] - (plane[0] * p[0] + plane[1] * p[1] + plane[2] * p[2])) / plane[1];
                        if (planes.every((q) => q === plane || p[0] * q[0] + y * q[1] + p[2] * q[2] <= q[3])) include(column, y);
                    }
                }
                for (const [a, b] of BOX_EDGES) includeCrossings(column, corners[a], corners[b]);
            });
        });
    },
);

/** Rasterizes a convex mesh, with three indices per triangle. */
export const rasterizeConvex = system(
    (world, vertices: readonly Vec3[], indices: ArrayLike<number>, area: number, mergeThreshold: number) => {
        recordTime(world, 'rasterize convex', () => {
            const faces: Face[] = [];
            for (let i = 0; i < indices.length; i += 3) {
                const face = createFace(vertices[indices[i]], vertices[indices[i + 1]], vertices[indices[i + 2]]);
                if (Math.abs(face.plane[1]) >= EPSILON) faces.push(face);
            }
            rasterizeShape(world, getPointsBounds(vertices), area, mergeThreshold, (column) => {
                for (const face of faces) intersectFace(column, face);
            });
        });
    },
);

function dot(a: Vec3, b: Vec3): number {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function subtract(a: Vec3, b: Vec3): Vec3 {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function cross(a: Vec3, b: Vec3): Vec3 {
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** The normal, and its dot product with every point on the plane. */
type Plane = [x: number, y: number, z: number, d: number];

function createPlane(normal: Vec3, point: Vec3): Plane {
    return [normal[0], normal[1], normal[2], dot(normal, point)];
}

function getPointsBounds(points: readonly Vec3[]): Box3 {
    const bounds: Box3 = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (const p of points) {
        for (let axis = 0; axis < 3; axis++) {
            bounds[axis] = Math.min(bounds[axis], p[axis]);
            bounds[axis + 3] = Math.max(bounds[axis + 3], p[axis]);
        }
    }
    return bounds;
}

function getCapsuleBounds(start: Vec3, end: Vec3, radius: number): Box3 {
    return [
        Math.min(start[0], end[0]) - radius,
        Math.min(start[1], end[1]) - radius,
        Math.min(start[2], end[2]) - radius,
        Math.max(start[0], end[0]) + radius,
        Math.max(start[1], end[1]) + radius,
        Math.max(start[2], end[2]) + radius,
    ];
}

function intersectSphere(column: Column, center: Vec3, radiusSqr: number) {
    const mx = clampX(column, center[0]) - center[0];
    const my = column.baseY - center[1];
    const mz = clampZ(column, center[2]) - center[2];
    const c = mx * mx + my * my + mz * mz - radiusSqr;
    const discriminant = my * my - c;
    if ((c > 0 && my > 0) || discriminant < 0) return;
    const root = Math.sqrt(discriminant);
    include(column, column.baseY + Math.max(0, -my - root));
    include(column, column.baseY + (-my + root));
}

/** The curved side of a cylinder. */
type CylinderSide = { start: Vec3; end: Vec3; axis: Vec3; radiusSqr: number };

function createCylinderSide(start: Vec3, end: Vec3, radius: number): CylinderSide {
    return { start, end, axis: subtract(end, start), radiusSqr: radius * radius };
}

/**
 * Includes the part of a vertical line that is inside of the cylinder.
 *
 * Based on Christer Ericson's "Real-Time Collision Detection".
 */
function intersectSide(column: Column, { start, axis, radiusSqr }: CylinderSide, x: number, z: number) {
    const mx = x - start[0];
    const my = column.baseY - start[1];
    const mz = z - start[2];
    const md = mx * axis[0] + my * axis[1] + mz * axis[2];
    const nd = axis[1];
    const dd = dot(axis, axis);
    const a = dd - nd * nd;
    const k = mx * mx + my * my + mz * mz - radiusSqr;
    const c = dd * k - md * md;
    if (Math.abs(a) < EPSILON) {
        // The line is parallel to the axis: either outside, or it goes through both caps.
        if (c > 0) return;
        include(column, column.baseY + Math.min(-my, nd - my));
        include(column, column.baseY + Math.max(-my, nd - my));
        return;
    }
    const b = dd * my - nd * md;
    const discriminant = b * b - a * c;
    if (discriminant < 0) return;
    const root = Math.sqrt(discriminant);

    // Move intersections beyond either end onto the cap.
    const toCap = (t: number): number => {
        if (md + t * nd < 0) {
            t = -md / nd;
            return k + t * (2 * my + t) <= 0 ? t : Number.NaN;
        }
        if (md + t * nd > dd) {
            t = (dd - md) / nd;
            return k + dd - 2 * md + t * (2 * (my - nd) + t) <= 0 ? t : Number.NaN;
        }
        return t;
    };
    const t1 = toCap((-b - root) / a);
    const t2 = toCap((-b + root) / a);
    if (Number.isNaN(t1) || Number.isNaN(t2)) return;
    include(column, column.baseY + Math.min(t1, t2));
    include(column, column.baseY + Math.max(t1, t2));
}

/** Includes the vertical lines through the points where the axis crosses the sides of the column. */
function intersectSlabs(column: Column, side: CylinderSide) {
    const { start, end, axis } = side;
    if (axis[0] * axis[0] + axis[2] * axis[2] <= EPSILON) return;
    const atX = (x: number) => {
        intersectSide(column, side, x, clampZ(column, start[2] + ((x - start[0]) / axis[0]) * axis[2]));
    };
    const atZ = (z: number) => {
        intersectSide(column, side, clampX(column, start[0] + ((z - start[2]) / axis[2]) * axis[0]), z);
    };
    if (Math.min(start[0], end[0]) < column.minX) atX(column.minX);
    if (Math.max(start[0], end[0]) > column.maxX) atX(column.maxX);
    if (Math.min(start[2], end[2]) < column.minZ) atZ(column.minZ);
    if (Math.max(start[2], end[2]) > column.maxZ) atZ(column.maxZ);
}

/** Includes the part of a segment in the plane of a cylinder cap that is inside the cap. */
function intersectCapEdge(column: Column, center: Vec3, radiusSqr: number, from: Vec3, to: Vec3) {
    const mx = from[0] - center[0];
    const my = from[1] - center[1];
    const mz = from[2] - center[2];
    const dx = to[0] - from[0];
    const dy = to[1] - from[1];
    const dz = to[2] - from[2];
    const lengthSqr = dx * dx + dy * dy + dz * dz;
    const b = (mx * dx + my * dy + mz * dz) / lengthSqr;
    const c = (mx * mx + my * my + mz * mz - radiusSqr) / lengthSqr;
    const discriminant = b * b - c;
    if (discriminant <= EPSILON) return;
    const root = Math.sqrt(discriminant);
    if (-b - root > 1 || -b + root < 0) return;
    include(column, from[1] + Math.max(0, -b - root) * dy);
    include(column, from[1] + Math.min(1, -b + root) * dy);
}

/** A triangle of a convex mesh. */
type Face = {
    vertices: readonly [Vec3, Vec3, Vec3];
    plane: Plane;
    /** planes that give two barycentric coordinates of a point */
    u: Plane;
    v: Plane;
    bounds: Box3;
};

function createFace(a: Vec3, b: Vec3, c: Vec3): Face {
    const plane = createPlane(cross(subtract(b, a), subtract(c, a)), a);
    const normal: Vec3 = [plane[0], plane[1], plane[2]];
    const createBarycentric = (edge: Vec3, onEdge: Vec3, opposite: Vec3): Plane => {
        const p = createPlane(cross(normal, edge), onEdge);
        const scale = 1 / (opposite[0] * p[0] + opposite[1] * p[1] + opposite[2] * p[2] - p[3]);
        return [p[0] * scale, p[1] * scale, p[2] * scale, p[3] * scale];
    };
    return {
        vertices: [a, b, c],
        plane,
        u: createBarycentric(subtract(c, b), b, a),
        v: createBarycentric(subtract(a, c), c, b),
        bounds: getPointsBounds([a, b, c]),
    };
}

function intersectFace(column: Column, { vertices, plane, u, v, bounds }: Face) {
    if (bounds[0] > column.maxX || bounds[3] < column.minX || bounds[2] > column.maxZ || bounds[5] < column.minZ) return;
    for (let i = 0; i < 3; i++) {
        const p = vertices[i];
        const isInside = p[0] >= column.minX && p[0] <= column.maxX && p[2] >= column.minZ && p[2] <= column.maxZ;
        if (isInside) include(column, p[1]);
        includeCrossings(column, p, vertices[(i + 1) % 3]);
    }
    // Vertical rays from the corners of the column.
    for (const p of column.corners) {
        const y = p[1] + (plane[3] - (plane[0] * p[0] + plane[1] * p[1] + plane[2] * p[2])) / plane[1];
        const s = p[0] * u[0] + y * u[1] + p[2] * u[2] - u[3];
        const t = p[0] * v[0] + y * v[1] + p[2] * v[2] - v[3];
        if (s >= 0 && s <= 1 && t >= 0 && 1 - s - t >= 0) include(column, y);
    }
}
