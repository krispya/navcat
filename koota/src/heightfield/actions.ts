import { createActions } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { buildLogActions } from '../build-log/actions';
import { reserve } from '../shared/tables';
import { addShape } from './rasterize-shape';
import { addMesh, addTriangle } from './rasterize-triangles';
import { createBox, createCapsule, createConvex, createCylinder, createSphere } from './shapes';
import { addSpan, NO_SPAN, SPAN } from './spans';
import { Cells, Heightfield, SlotPool, SolidSlots } from './traits';

/**
 * Initial slots per cell. Reserving space up front lets most scenes reuse the same arrays throughout rasterization.
 */
const SPANS_PER_CELL = 1.5;

/** What to do with the heightfield of a world. `mergeThreshold` is for `addSpan`. */
export const heightfieldActions = createActions((world) => {
    const { recordTime } = buildLogActions(world);

    return {
        /** Starts an empty heightfield, to rasterize shapes to. Replaces the last one of the world. */
        createHeightfield(width: number, height: number, bounds: Box3, cellSize: number, cellHeight: number) {
            world.set(Heightfield, { width, height, bounds, cellSize, cellHeight });
            const count = width * height;
            const cells = world.get(Cells)!;
            cells.resize(count + 1);
            cells.columns.slot.fill(NO_SPAN, 0, count);
            reserve(world.get(SolidSlots)!, Math.ceil(count * SPANS_PER_CELL) + 1);
            const pool = world.get(SlotPool)!;
            pool.resize(1);
            pool.columns.end[0] = SPAN;
            pool.columns.unused[0] = NO_SPAN;
        },

        /**
         * Adds a span to the cell `x + z * width`, and merges it with every span it touches. The higher area wins when the tops are
         * within `mergeThreshold` of each other.
         */
        addSpan(cell: number, min: number, max: number, area: number, mergeThreshold: number) {
            addSpan(world, cell, min, max, area, mergeThreshold);
        },

        /** Rasterizes an indexed triangle mesh. `areas` has the area of each triangle. */
        rasterizeTriangles(positions: ArrayLike<number>, indices: ArrayLike<number>, areas: Uint8Array, mergeThreshold: number) {
            recordTime('rasterize triangles', () => addMesh(world, positions, indices, areas, mergeThreshold));
        },

        /** Rasterizes one triangle. */
        rasterizeTriangle(a: Vec3, b: Vec3, c: Vec3, area: number, mergeThreshold: number) {
            addTriangle(world, a, b, c, area, mergeThreshold);
        },

        rasterizeSphere(center: Vec3, radius: number, area: number, mergeThreshold: number) {
            recordTime('rasterize sphere', () => addShape(world, createSphere(center, radius), area, mergeThreshold));
        },

        rasterizeCapsule(start: Vec3, end: Vec3, radius: number, area: number, mergeThreshold: number) {
            recordTime('rasterize capsule', () => addShape(world, createCapsule(start, end, radius), area, mergeThreshold));
        },

        rasterizeCylinder(start: Vec3, end: Vec3, radius: number, area: number, mergeThreshold: number) {
            recordTime('rasterize cylinder', () => addShape(world, createCylinder(start, end, radius), area, mergeThreshold));
        },

        /** Rasterizes a box given by its center and the vectors from the center to three of its faces. */
        rasterizeBox(center: Vec3, halfEdges: readonly [Vec3, Vec3, Vec3], area: number, mergeThreshold: number) {
            recordTime('rasterize box', () => addShape(world, createBox(center, halfEdges), area, mergeThreshold));
        },

        /** Rasterizes a convex mesh, with three indices per triangle. */
        rasterizeConvex(vertices: readonly Vec3[], indices: ArrayLike<number>, area: number, mergeThreshold: number) {
            recordTime('rasterize convex', () => addShape(world, createConvex(vertices, indices), area, mergeThreshold));
        },
    };
});
