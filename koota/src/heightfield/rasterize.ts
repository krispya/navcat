import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import type { BuildLogger } from '../build-log/actions';
import { reserve, resize } from '../shared/rows';
import type { Heightfield } from './data';
import { addShape } from './rasterize-shape';
import { addMesh, addTriangle } from './rasterize-triangles';
import { createBox, createCapsule, createConvex, createCylinder, createSphere } from './shapes';
import { NO_SPAN, SPAN } from './spans';

// What to do with a heightfield. `mergeThreshold` is for `addSpan`.

export { addSpan } from './spans';

/**
 * Initial slots per cell. Reserving space up front lets most scenes reuse the same arrays throughout rasterization.
 */
const SPANS_PER_CELL = 1.5;

/** Empties a heightfield, to rasterize shapes to. */
export function resetHeightfield(
    heightfield: Heightfield,
    width: number,
    height: number,
    bounds: Box3,
    cellSize: number,
    cellHeight: number,
) {
    heightfield.width = width;
    heightfield.height = height;
    heightfield.bounds = [bounds[0], bounds[1], bounds[2], bounds[3], bounds[4], bounds[5]];
    heightfield.cellSize = cellSize;
    heightfield.cellHeight = cellHeight;
    const count = width * height;
    const cells = heightfield.cells;
    resize(cells, count + 1);
    cells.columns.slot.fill(NO_SPAN, 0, count);
    reserve(heightfield.solidSlots, Math.ceil(count * SPANS_PER_CELL) + 1);
    heightfield.slotPool.end = SPAN;
    heightfield.slotPool.unused = NO_SPAN;
}

/** Rasterizes an indexed triangle mesh. `areas` has the area of each triangle. */
export function rasterizeTriangles(
    log: BuildLogger,
    heightfield: Heightfield,
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    areas: Uint8Array,
    mergeThreshold: number,
) {
    log.recordTime('rasterize triangles', () => addMesh(heightfield, positions, indices, areas, mergeThreshold));
}

/** Rasterizes one triangle. */
export function rasterizeTriangle(heightfield: Heightfield, a: Vec3, b: Vec3, c: Vec3, area: number, mergeThreshold: number) {
    addTriangle(heightfield, a, b, c, area, mergeThreshold);
}

export function rasterizeSphere(
    log: BuildLogger,
    heightfield: Heightfield,
    center: Vec3,
    radius: number,
    area: number,
    mergeThreshold: number,
) {
    log.recordTime('rasterize sphere', () => addShape(heightfield, createSphere(center, radius), area, mergeThreshold));
}

export function rasterizeCapsule(
    log: BuildLogger,
    heightfield: Heightfield,
    start: Vec3,
    end: Vec3,
    radius: number,
    area: number,
    mergeThreshold: number,
) {
    log.recordTime('rasterize capsule', () => addShape(heightfield, createCapsule(start, end, radius), area, mergeThreshold));
}

export function rasterizeCylinder(
    log: BuildLogger,
    heightfield: Heightfield,
    start: Vec3,
    end: Vec3,
    radius: number,
    area: number,
    mergeThreshold: number,
) {
    log.recordTime('rasterize cylinder', () => addShape(heightfield, createCylinder(start, end, radius), area, mergeThreshold));
}

/** Rasterizes a box given by its center and the vectors from the center to three of its faces. */
export function rasterizeBox(
    log: BuildLogger,
    heightfield: Heightfield,
    center: Vec3,
    halfEdges: readonly [Vec3, Vec3, Vec3],
    area: number,
    mergeThreshold: number,
) {
    log.recordTime('rasterize box', () => addShape(heightfield, createBox(center, halfEdges), area, mergeThreshold));
}

/** Rasterizes a convex mesh, with three indices per triangle. */
export function rasterizeConvex(
    log: BuildLogger,
    heightfield: Heightfield,
    vertices: readonly Vec3[],
    indices: ArrayLike<number>,
    area: number,
    mergeThreshold: number,
) {
    log.recordTime('rasterize convex', () => addShape(heightfield, createConvex(vertices, indices), area, mergeThreshold));
}
