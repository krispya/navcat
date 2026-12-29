// Changes to the areas of a compact heightfield, before it is partitioned into regions.

import { system, type World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { pointInPoly } from '../shared/geometry';
import { NULL_AREA } from './common';
import { spreadDistancesBackwards } from './compact-heightfield';
import { Cells, CompactHeightfield, OpenSpans, SpanScratch } from './traits';

/** Find distances to unwalkable spans and edges. Each straight step costs two and each diagonal step costs three. */
function findDistancesToBoundary(
    count: number,
    areas: Uint8Array,
    neighbours: Int32Array,
    distances: Float64Array,
    minDistance = 0,
) {
    distances[0] = 0xffff;
    let previous = 0xffff;
    for (let i = 1; i < count; i++) {
        const left = neighbours[i << 2];
        const up = neighbours[(i << 2) + 1];
        const right = neighbours[(i << 2) + 2];
        const down = neighbours[(i << 2) + 3];
        const isInside =
            +(areas[i] !== NULL_AREA) &
            +(areas[left] !== NULL_AREA) &
            +(areas[up] !== NULL_AREA) &
            +(areas[right] !== NULL_AREA) &
            +(areas[down] !== NULL_AREA);
        const current = -isInside & 255;
        const a = distances[down] + 2;
        const b = distances[neighbours[(left << 2) + 3]] + 3;
        const c = distances[neighbours[(down << 2) + 2]] + 3;
        const rest = Math.min(Math.min(current, a), Math.min(b, c));
        const straight = (left === i - 1 ? previous : distances[left]) + 2;
        previous = Math.min(straight, rest);
        distances[i] = previous;
    }
    spreadDistancesBackwards(count, areas, neighbours, distances, minDistance);
}

/** Removes walkable space closer than `walkableRadiusVoxels` to an obstacle or edge. */
export const erodeWalkableArea = system((world, walkableRadiusVoxels: number) => {
    const {
        count,
        columns: { area, neighbours },
    } = world.get(OpenSpans)!;
    const { value: distances } = world.get(SpanScratch)!.columns;
    findDistancesToBoundary(count, area, neighbours, distances, walkableRadiusVoxels * 2);
});

export type WalkableRadiusThreshold = { area: number; walkableRadiusVoxels: number };

/**
 * Erodes for the smallest agent, and gives space that is too narrow for larger ones the area of the smallest threshold it
 * fails, so that query filters can exclude it.
 */
export const erodeAndMarkWalkableAreas = system(
    (world, baseWalkableRadiusVoxels: number, thresholds: readonly WalkableRadiusThreshold[]) => {
        const sorted = [...thresholds].sort((a, b) => a.walkableRadiusVoxels - b.walkableRadiusVoxels);
        const {
            count,
            columns: { area: areas, neighbours },
        } = world.get(OpenSpans)!;
        const { value: distances } = world.get(SpanScratch)!.columns;
        findDistancesToBoundary(count, areas, neighbours, distances);
        for (let i = 1; i < count; i++) {
            if (distances[i] < baseWalkableRadiusVoxels * 2) {
                areas[i] = NULL_AREA;
            } else {
                const threshold = sorted.find(({ walkableRadiusVoxels }) => distances[i] < walkableRadiusVoxels * 2);
                if (threshold) areas[i] = threshold.area;
            }
        }
    },
);

/**
 * Sets the area of walkable spans with a floor inside `bounds`, in columns whose center is somewhere that `contains` returns
 * true for.
 */
function markArea(world: World, bounds: Box3, area: number, contains: (x: number, z: number) => boolean) {
    const { width, height, bounds: gridBounds, cellSize, cellHeight } = world.get(CompactHeightfield)!;
    const { open: cells } = world.get(Cells)!.columns;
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

/** Sets the area of walkable spans in every column that a box touches. */
export const markBoxArea = system((world, bounds: Box3, area: number) => {
    markArea(world, bounds, area, () => true);
});

/** Sets the area of walkable spans inside a box that is rotated around the y axis. */
export const markRotatedBoxArea = system((world, center: Vec3, halfExtents: Vec3, angleRadians: number, area: number) => {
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
});

/** Sets the area of walkable spans between two heights, above or below a convex polygon. */
export const markConvexPolyArea = system((world, vertices: readonly Vec3[], minY: number, maxY: number, area: number) => {
    if (vertices.length === 0) return;
    const points = new Float64Array(vertices.flat());
    const xs = vertices.map((v) => v[0]);
    const zs = vertices.map((v) => v[2]);
    const bounds: Box3 = [Math.min(...xs), minY, Math.min(...zs), Math.max(...xs), maxY, Math.max(...zs)];
    const p: Vec3 = [0, 0, 0];
    markArea(world, bounds, area, (x, z) => {
        p[0] = x;
        p[2] = z;
        return pointInPoly(points, 0, vertices.length, p);
    });
});

/** Sets the area of walkable spans inside an upright cylinder that stands on `position`. */
export const markCylinderArea = system((world, position: Vec3, radius: number, height: number, area: number) => {
    const [px, py, pz] = position;
    markArea(world, [px - radius, py, pz - radius, px + radius, py + height, pz + radius], area, (x, z) => {
        const dx = x - px;
        const dz = z - pz;
        return dx * dx + dz * dz < radius * radius;
    });
});

/** the areas of a span and the ones around it */
const nearby = new Uint8Array(9);

/** Replaces the area of each walkable span with the median of the 3 by 3 cells around it, to remove noise. */
export const medianFilterWalkableArea = system((world) => {
    const spans = world.get(OpenSpans)!;
    const { area: areas, neighbours } = spans.columns;
    const { value: source } = world.get(SpanScratch)!.columns;
    for (let i = 0; i < spans.count; i++) source[i] = areas[i];
    for (let i = 1; i < spans.count; i++) {
        const area = source[i];
        if (area === NULL_AREA) continue;
        nearby.fill(area);
        for (let dir = 0; dir < 4; dir++) {
            const a = neighbours[i * 4 + dir];
            const b = neighbours[a * 4 + ((dir + 1) & 3)];
            if (source[a] !== NULL_AREA) nearby[dir * 2] = source[a];
            if (source[b] !== NULL_AREA) nearby[dir * 2 + 1] = source[b];
        }
        areas[i] = nearby.sort()[4];
    }
});
