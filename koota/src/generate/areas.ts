// Changes to the areas of a compact heightfield, before it is partitioned into regions.

import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { pointInPoly } from '../shared/geometry';
import type { int } from '../shared/integers';
import { columnsOf, overTables } from '../shared/tables';
import { NULL_AREA } from './common';
import { ROWS_PER_CALL, spreadDistancesBackwards } from './compact-heightfield';
import { Cell, CompactHeightfield, OpenSpan, SpanScratch } from './traits';

const erodeLoops = overTables([OpenSpan, SpanScratch], ({ area: areas, neighbours }, { value: distances }) => {
    /**
     * The first pass for the distances to a span that isn't walkable or to an edge, from the first span to the last.
     *
     * A span starts with 255 when it and the neighbours on every side are walkable, and with 0 otherwise. That isn't stored
     * first: the pass only looks at spans before the current one, which already have their distance from it. So the start of
     * each span is found here, right before it is used.
     *
     * The rest is the same as for the distance field: see `forwards` there.
     */
    function forwards(start: int, end: int) {
        let previous = 0xffff;
        for (let i = start; i < end; i++) {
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
    }
    /**
     * The second pass for the distances, from the last span to the first, like `backwards` of the compact heightfield. It also
     * removes the area of each span that is closer than `minDistance`, as soon as its distance is known: nothing after that
     * reads the area or changes the distance.
     */
    function backwardsAndErode(start: int, end: int, minDistance: int) {
        let previous = 0xffff;
        for (let i = end - 1; i >= start; i--) {
            const current = distances[i];
            const right = neighbours[(i << 2) + 2];
            const up = neighbours[(i << 2) + 1];
            const a = distances[up] + 2;
            const b = distances[neighbours[(right << 2) + 1]] + 3;
            const c = distances[neighbours[up << 2]] + 3;
            const rest = Math.min(Math.min(current, a), Math.min(b, c));
            const straight = (right === i + 1 ? previous : distances[right]) + 2;
            previous = Math.min(straight, rest);
            distances[i] = previous;
            // Which spans are too close is hard to predict. So every area is written: as it is, or as 0, which is `NULL_AREA`.
            areas[i] &= -+(previous >= minDistance);
        }
    }
    return { forwards, backwardsAndErode };
});

/** The first pass for how far each span is from a span that isn't walkable or from an edge, in `SpanScratch.value`. */
function findDistancesToBoundaryForwards(world: World) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { forwards } = erodeLoops(world);
    // A missing neighbour is far away from everything.
    columnsOf(world, SpanScratch).value[0] = 0xffff;
    // Several rows per call. A span at the start of a row has no span to its left, so it doesn't use what the row before
    // left in `previous`.
    for (let z = 0; z < height; z += ROWS_PER_CALL) {
        forwards(cells[z * width], cells[Math.min(height, z + ROWS_PER_CALL) * width]);
    }
}

/** Removes walkable space closer than `walkableRadiusVoxels` to an obstacle or edge. */
export function erodeWalkableArea(world: World, walkableRadiusVoxels: number) {
    findDistancesToBoundaryForwards(world);
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { backwardsAndErode } = erodeLoops(world);
    for (let z = height; z > 0; z -= ROWS_PER_CALL) {
        backwardsAndErode(cells[Math.max(0, z - ROWS_PER_CALL) * width], cells[z * width], walkableRadiusVoxels * 2);
    }
}

export type WalkableRadiusThreshold = { area: number; walkableRadiusVoxels: number };

/**
 * Erodes for the smallest agent, and gives space that is too narrow for larger ones the area of the smallest threshold it
 * fails, so that query filters can exclude it.
 */
export function erodeAndMarkWalkableAreas(
    world: World,
    baseWalkableRadiusVoxels: number,
    thresholds: readonly WalkableRadiusThreshold[],
) {
    const sorted = [...thresholds].sort((a, b) => a.walkableRadiusVoxels - b.walkableRadiusVoxels);
    findDistancesToBoundaryForwards(world);
    spreadDistancesBackwards(world);
    const { spanCount } = world.get(CompactHeightfield)!;
    const { area: areas } = columnsOf(world, OpenSpan);
    const { value: distances } = columnsOf(world, SpanScratch);
    for (let i = 1; i < spanCount; i++) {
        if (distances[i] < baseWalkableRadiusVoxels * 2) {
            areas[i] = NULL_AREA;
        } else {
            const threshold = sorted.find(({ walkableRadiusVoxels }) => distances[i] < walkableRadiusVoxels * 2);
            if (threshold) areas[i] = threshold.area;
        }
    }
}

/**
 * Sets the area of walkable spans with a floor inside `bounds`, in columns whose center is somewhere that `contains` returns
 * true for.
 */
function markArea(world: World, bounds: Box3, area: number, contains: (x: number, z: number) => boolean) {
    const { width, height, bounds: gridBounds, cellSize, cellHeight } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { y, area: areas } = columnsOf(world, OpenSpan);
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
export function markBoxArea(world: World, bounds: Box3, area: number) {
    markArea(world, bounds, area, () => true);
}

/** Sets the area of walkable spans inside a box that is rotated around the y axis. */
export function markRotatedBoxArea(world: World, center: Vec3, halfExtents: Vec3, angleRadians: number, area: number) {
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
}

/** Sets the area of walkable spans between two heights, above or below a convex polygon. */
export function markConvexPolyArea(world: World, vertices: readonly Vec3[], minY: number, maxY: number, area: number) {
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
}

/** Sets the area of walkable spans inside an upright cylinder that stands on `position`. */
export function markCylinderArea(world: World, position: Vec3, radius: number, height: number, area: number) {
    const [px, py, pz] = position;
    markArea(world, [px - radius, py, pz - radius, px + radius, py + height, pz + radius], area, (x, z) => {
        const dx = x - px;
        const dz = z - pz;
        return dx * dx + dz * dz < radius * radius;
    });
}

/** the areas of a span and the ones around it */
const nearby = new Uint8Array(9);

/** Replaces the area of each walkable span with the median of the 3 by 3 cells around it, to remove noise. */
export function medianFilterWalkableArea(world: World) {
    const { spanCount } = world.get(CompactHeightfield)!;
    const { area: areas, neighbours } = columnsOf(world, OpenSpan);
    const { value: source } = columnsOf(world, SpanScratch);
    for (let i = 0; i < spanCount; i++) source[i] = areas[i];
    for (let i = 1; i < spanCount; i++) {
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
}
