import { createActions, type World } from 'koota';
import { type Vec3, vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { NULL_AREA } from '../input-mesh/traits';
import { pointInPoly } from '../shared/geometry';
import { CompactHeightfield, OpenCells, OpenSpans } from './traits';

/** What to do with the compact heightfield of a world: give an area to a part of it, before it is partitioned into regions. */
export const compactHeightfieldActions = createActions((world) => ({
    /** Sets the area of walkable spans in every column that a box touches. */
    markBoxArea(bounds: Box3, area: number) {
        markArea(world, bounds, area, () => true);
    },

    /** Sets the area of walkable spans inside a box that is rotated around the y axis. */
    markRotatedBoxArea(center: Vec3, halfExtents: Vec3, angleRadians: number, area: number) {
        const sin = Math.sin(angleRadians);
        const cos = Math.cos(angleRadians);
        const [hx, hy, hz] = halfExtents;
        let minX = Number.POSITIVE_INFINITY;
        let minZ = Number.POSITIVE_INFINITY;
        let maxX = Number.NEGATIVE_INFINITY;
        let maxZ = Number.NEGATIVE_INFINITY;
        for (let corner = 0; corner < 4; corner++) {
            const x = corner & 1 ? hx : -hx;
            const z = corner & 2 ? hz : -hz;
            const worldX = center[0] + cos * x - sin * z;
            const worldZ = center[2] + sin * x + cos * z;
            minX = Math.min(minX, worldX);
            minZ = Math.min(minZ, worldZ);
            maxX = Math.max(maxX, worldX);
            maxZ = Math.max(maxZ, worldZ);
        }
        markArea(world, [minX, center[1] - hy, minZ, maxX, center[1] + hy, maxZ], area, (x, z) => {
            const dx = x - center[0];
            const dz = z - center[2];
            return Math.abs(cos * dx - sin * dz) <= hx && Math.abs(sin * dx + cos * dz) <= hz;
        });
    },

    /** Sets the area of walkable spans between two heights, above or below a convex polygon. */
    markConvexPolyArea(vertices: readonly Vec3[], minY: number, maxY: number, area: number) {
        if (vertices.length === 0) return;
        const points = new Float64Array(vertices.flat());
        const xs = vertices.map((v) => v[0]);
        const zs = vertices.map((v) => v[2]);
        const bounds: Box3 = [Math.min(...xs), minY, Math.min(...zs), Math.max(...xs), maxY, Math.max(...zs)];
        const p = vec3.create();
        markArea(world, bounds, area, (x, z) => {
            p[0] = x;
            p[2] = z;
            return pointInPoly(points, 0, vertices.length, p);
        });
    },

    /** Sets the area of walkable spans inside an upright cylinder that stands on `position`. */
    markCylinderArea(position: Vec3, radius: number, height: number, area: number) {
        const [px, py, pz] = position;
        markArea(world, [px - radius, py, pz - radius, px + radius, py + height, pz + radius], area, (x, z) => {
            const dx = x - px;
            const dz = z - pz;
            return dx * dx + dz * dz < radius * radius;
        });
    },
}));

/**
 * Sets the area of walkable spans with a floor inside `bounds`, in columns whose center is somewhere that `contains` returns
 * true for.
 */
function markArea(world: World, bounds: Box3, area: number, contains: (x: number, z: number) => boolean) {
    const { width, height, bounds: gridBounds, cellSize, cellHeight } = world.get(CompactHeightfield)!;
    const { first: cells } = world.get(OpenCells)!.columns;
    const { y, area: areas } = world.get(OpenSpans)!.columns;
    const [originX, originY, originZ] = gridBounds;
    const x0 = Math.max(0, Math.floor((bounds[0] - originX) / cellSize));
    const z0 = Math.max(0, Math.floor((bounds[2] - originZ) / cellSize));
    const x1 = Math.min(width - 1, Math.floor((bounds[3] - originX) / cellSize));
    const z1 = Math.min(height - 1, Math.floor((bounds[5] - originZ) / cellSize));
    const minY = Math.floor((bounds[1] - originY) / cellHeight);
    const maxY = Math.floor((bounds[4] - originY) / cellHeight);
    for (let z = z0; z <= z1; z++) {
        for (let x = x0; x <= x1; x++) {
            if (!contains(originX + (x + 0.5) * cellSize, originZ + (z + 0.5) * cellSize)) continue;
            for (let i = cells[x + z * width]; i < cells[x + z * width + 1]; i++) {
                if (y[i] >= minY && y[i] <= maxY && areas[i] !== NULL_AREA) areas[i] = area;
            }
        }
    }
}
