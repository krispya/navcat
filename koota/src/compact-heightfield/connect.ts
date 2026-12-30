import type { SolidSpans } from '../heightfield/traits';
import { NULL_AREA } from '../input-mesh/traits';
import { type int, maxInt, minInt } from '../shared/integers';
import type { ColumnsOf } from '../shared/tables';
import type { OpenSpans } from './traits';

/** Copies the walkable spans of a row of solid ones, starting at index `span`. Returns the index after the last one. */
export function copyRow(
    starts: Int32Array,
    solid: ColumnsOf<typeof SolidSpans>,
    cells: Int32Array,
    open: ColumnsOf<typeof OpenSpans>,
    width: int,
    z: int,
    span: int,
): number {
    const { max: maxs, ceiling: ceilings, area: solidAreas } = solid;
    const { y, h, area: areas } = open;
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

/** How many spans up in a column a connection can lead. */
export const MAX_LAYERS = 0x3f - 1;

/** Connects the spans of a row with each other and with the next row. Returns the highest layer that was needed. */
export function connectRow(
    cells: Int32Array,
    open: ColumnsOf<typeof OpenSpans>,
    width: int,
    height: int,
    z: int,
    walkableHeight: int,
    walkableClimb: int,
): number {
    const { y, h, neighbours } = open;
    const row = z * width;
    let layers = 0;
    // Every pair of columns once. First each column with the next one along x, which starts where this one ends.
    let start = cells[row];
    let end = cells[row + 1];
    for (let column = row; column < row + width - 1; column++) {
        const last = cells[column + 2];
        const pair = connect(start, end, end, last, 2);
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
        const pair = connect(start, end, first, last, 1);
        layers = Math.max(layers, pair);
        start = end;
        first = last;
    }
    return layers;

    /** Connects the spans from `start` to `end` with the ones from `first` to `last`, which are in the direction `dir`. */
    /* @inline */ function connect(start: int, end: int, first: int, last: int, dir: int): number {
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
        const there = connectColumns(start, end, first, last, dir);
        const back = connectColumns(first, last, start, end, dir ^ 2);
        return Math.max(there, back);
    }

    /** Gives each span from `start` to `end` the lowest span from `first` to `last` that it can reach. */
    /* @inline */ function connectColumns(start: int, end: int, first: int, last: int, dir: int): number {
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
}
