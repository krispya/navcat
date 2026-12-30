import { system } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { Cells, Heightfield, SolidSpans } from '../heightfield/traits';
import { NULL_AREA } from '../input-mesh/config';
import { reserve } from '../shared/tables';
import { connectRow, copyRow, MAX_LAYERS } from './connect';
import { findDistancesToBoundary } from './distances';
import { CompactHeightfield, OpenCells, OpenSpans, SpanScratch } from './traits';

/** Turns the walkable spans of the heightfield into the open space above them, and connects it. */
export const buildCompactHeightfield = system((world, walkableHeightVoxels: number, walkableClimbVoxels: number) => {
    const { width, height, bounds, cellSize, cellHeight } = world.get(Heightfield)!;
    const spans = world.get(OpenSpans)!;
    // Open spans are made from solid ones, and there is one more that stands for a missing neighbour. All of them start without
    // anything that the last build left behind.
    spans.resize(0);
    const solid = world.get(SolidSpans)!;
    spans.resize(solid.count + 1);
    reserve(world.get(SpanScratch)!, spans.count);
    world.get(OpenCells)!.resize(width * height + 1);
    const { solid: starts } = world.get(Cells)!.columns;
    const { first: cells } = world.get(OpenCells)!.columns;
    let spanCount = 1;
    for (let z = 0; z < height; z++) spanCount = copyRow(starts, solid.columns, cells, spans.columns, width, z, spanCount);
    cells[width * height] = spanCount;
    spans.resize(spanCount);
    world.set(CompactHeightfield, {
        width,
        height,
        bounds: [bounds[0], bounds[1], bounds[2], bounds[3], bounds[4] + walkableHeightVoxels * cellHeight, bounds[5]],
        cellSize,
        cellHeight,
        walkableHeightVoxels,
        walkableClimbVoxels,
    });

    let layers = 0;
    for (let z = 0; z < height; z++) {
        layers = Math.max(layers, connectRow(cells, spans.columns, width, height, z, walkableHeightVoxels, walkableClimbVoxels));
    }
    if (layers > MAX_LAYERS) {
        const { warn } = buildLogActions(world);
        warn(`buildCompactHeightfield: the heightfield has too many layers, ${layers} of at most ${MAX_LAYERS}`);
    }
});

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
