import type { World } from 'koota';
import { type int, maxInt, minInt } from '../shared/integers';
import { columnsOf, overTables, reserveRows } from '../shared/tables';
import { NULL_AREA } from './common';
import { SPANS_PER_CELL } from './heightfield';
import { warn } from './logs';
import { Cell, CompactHeightfield, Heightfield, OpenSpan, SolidSpan, SpanScratch } from './traits';

/**
 * How many rows of cells a loop over spans gets per call. Rows can be short, and a call costs as much as the work for a few
 * spans. With all rows in one call, V8 would only compile the loop while it runs.
 */
export const ROWS_PER_CALL = 8;

/** How many spans up in a column a connection can lead. */
const MAX_LAYERS = 0x3f - 1;

/** Turns the walkable spans of the heightfield into the open space above them, and connects it. */
export function buildCompactHeightfield(world: World, walkableHeightVoxels: number, walkableClimbVoxels: number) {
    const { width, height, bounds, cellSize, cellHeight } = world.get(Heightfield)!;
    // Open spans are made from solid ones, and there is one more that stands for a missing neighbour.
    const solidCount = columnsOf(world, Cell).solid[width * height];
    reserveRows(world, Math.max(solidCount, Math.ceil(width * height * SPANS_PER_CELL)) + 1, OpenSpan, SpanScratch);
    const { copyRow, connectRow } = compactLoops(world);
    let spanCount = 1;
    for (let z = 0; z < height; z++) spanCount = copyRow(width, z, spanCount);
    columnsOf(world, Cell).open[width * height] = spanCount;
    world.upsert(CompactHeightfield, {
        width,
        height,
        bounds: [bounds[0], bounds[1], bounds[2], bounds[3], bounds[4] + walkableHeightVoxels * cellHeight, bounds[5]],
        cellSize,
        cellHeight,
        walkableHeightVoxels,
        walkableClimbVoxels,
        borderSize: 0,
        maxDistance: 0,
        maxRegions: 0,
        spanCount,
    });
    // The spans still have what the last build left behind.
    const { y, h, area, region, distance, neighbours } = columnsOf(world, OpenSpan);
    y[0] = h[0] = area[0] = 0;
    region.fill(0, 0, spanCount);
    distance.fill(0, 0, spanCount);
    neighbours.fill(0, 0, spanCount * 4);

    let layers = 0;
    for (let z = 0; z < height; z++) {
        layers = Math.max(layers, connectRow(width, height, z, walkableHeightVoxels, walkableClimbVoxels));
    }
    if (layers > MAX_LAYERS) {
        warn(world, `buildCompactHeightfield: the heightfield has too many layers, ${layers} of at most ${MAX_LAYERS}`);
    }
}

const compactLoops = overTables(
    [Cell, SolidSpan, OpenSpan],
    ({ solid: starts, open: cells }, { max: maxs, ceiling: ceilings, area: solidAreas }, { y, h, area: areas, neighbours }) => {
        /** Copies the walkable spans of a row, starting at index `span`. Returns the index after the last one. */
        function copyRow(width: int, z: int, span: int): number {
            let i = starts[z * width];
            for (let column = z * width; column < (z + 1) * width; column++) {
                cells[column] = span;
                const end = starts[column + 1];
                for (; i < end; i++) {
                    // Which spans are walkable is hard to predict. So every span is written, and the next one overwrites it
                    // when it wasn't walkable.
                    const area = solidAreas[i];
                    y[span] = maxs[i];
                    h[span] = maxInt(0, minInt(0xff, ceilings[i] - maxs[i]));
                    areas[span] = area;
                    span += +(area !== NULL_AREA);
                }
            }
            return span;
        }

        /** Connects the spans of a row with each other and with the next row. Returns the highest layer that was needed. */
        function connectRow(width: int, height: int, z: int, walkableHeight: int, walkableClimb: int): number {
            const row = z * width;
            let layers = 0;
            // Every pair of columns once. First each column with the next one along x, which starts where this one ends.
            let start = cells[row];
            let end = cells[row + 1];
            for (let column = row; column < row + width - 1; column++) {
                const last = cells[column + 2];
                const pair = connect(start, end, end, last, 2, walkableHeight, walkableClimb);
                layers = Math.max(layers, pair);
                start = end;
                end = last;
            }
            if (z + 1 === height) return layers;
            // Then with the next one along z. A column ends where the next one starts here as well, so each start is read once.
            start = cells[row];
            let first = cells[row + width];
            for (let column = row; column < row + width; column++) {
                const end = cells[column + 1];
                const last = cells[column + width + 1];
                const pair = connect(start, end, first, last, 1, walkableHeight, walkableClimb);
                layers = Math.max(layers, pair);
                start = end;
                first = last;
            }
            return layers;
        }

        /** Connects the spans from `start` to `end` with the ones from `first` to `last`, which are in the direction `dir`. */
        /* @inline */ function connect(
            start: int,
            end: int,
            first: int,
            last: int,
            dir: int,
            walkableHeight: int,
            walkableClimb: int,
        ): number {
            if (end - start === 1 && last - first === 1) {
                // Most columns have one span, and then the connection is the same both ways. Each height is read once.
                const floor = y[start];
                const otherFloor = y[first];
                const step = otherFloor - floor;
                if (step > walkableClimb || step < -walkableClimb) return 0;
                const gapTop = minInt(floor + h[start], otherFloor + h[first]);
                if (gapTop - maxInt(floor, otherFloor) < walkableHeight) return 0;
                neighbours[(start << 2) + dir] = first;
                neighbours[(first << 2) + (dir ^ 2)] = start;
                return 0;
            }
            if (start === end || first === last) return 0;
            const there = connectColumns(start, end, first, last, dir, walkableHeight, walkableClimb);
            const back = connectColumns(first, last, start, end, dir ^ 2, walkableHeight, walkableClimb);
            return Math.max(there, back);
        }

        /** Gives each span from `start` to `end` the lowest span from `first` to `last` that it can reach. */
        /* @inline */ function connectColumns(
            start: int,
            end: int,
            first: int,
            last: int,
            dir: int,
            walkableHeight: int,
            walkableClimb: int,
        ): number {
            let layers = 0;
            for (let i = start; i < end; i++) {
                const floor = y[i];
                const ceiling = floor + h[i];
                for (let n = first; n < last; n++) {
                    // The step has to be low enough to climb, and the gap high enough to walk through. Spans are sorted by
                    // height, so the ones after a span that is too high are too high as well.
                    const otherFloor = y[n];
                    const step = otherFloor - floor;
                    if (step > walkableClimb) break;
                    if (step < -walkableClimb) continue;
                    if (minInt(ceiling, otherFloor + h[n]) - maxInt(floor, otherFloor) < walkableHeight) continue;
                    layers = Math.max(layers, n - first);
                    if (n - first > MAX_LAYERS) continue;
                    neighbours[(i << 2) + dir] = n;
                    break;
                }
            }
            return layers;
        }

        return { copyRow, connectRow };
    },
);

/**
 * The second of the two passes that find distances in `SpanScratch.value`, 2 for a straight step and 3 for a diagonal one. It
 * goes from the last span to the first, and each span looks at the ones after it.
 *
 * The first pass goes from the first span to the last, and each span looks at the ones before it. It belongs to the caller,
 * because it also finds where the distances start: see `forwards` of the distance field and of the erosion. Before it, the
 * distance of span 0 must be 0xffff: a missing neighbour is far away from everything.
 *
 * Spans of a column never connect to each other, so going through the spans in order is the same as going through the cells.
 */
export function spreadDistancesBackwards(world: World) {
    const { width, height } = world.get(CompactHeightfield)!;
    const { open: cells } = columnsOf(world, Cell);
    const { backwards } = spreadLoops(world);
    // Several rows per call. A span at the end of a row has no span to its right, so it doesn't use what the row after left
    // in `previous`.
    for (let z = height; z > 0; z -= ROWS_PER_CALL) {
        backwards(cells[Math.max(0, z - ROWS_PER_CALL) * width], cells[z * width]);
    }
}

const spreadLoops = overTables([OpenSpan, SpanScratch], ({ neighbours }, { value: distances }) => {
    // Each span waits for the distance of the one after it, which is the slowest part. So everything else is done first. The
    // distance of the last span stays in `previous` to not read it from memory right after writing it.
    //
    // A span with distance 0 keeps it, because nothing here is smaller. It isn't skipped: which spans have 0 is hard to predict,
    // and a wrong guess costs more than the work.
    function backwards(start: int, end: int) {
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
        }
    }
    return { backwards };
});
