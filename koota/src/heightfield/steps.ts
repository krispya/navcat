import { NULL_AREA } from '../input-mesh/data';
import type { int } from '../shared/integers';
import { resize } from '../shared/rows';
import { step } from '../shared/step';
import { type Heightfield, MAX_HEIGHT } from './data';
import { NO_SPAN, SPAN, SPAN_AREA, SPAN_MAX, SPAN_MIN } from './spans';

/** Sorts the spans of the heightfield by cell, for the filters. */
export const sortSpans = step(function sortSpans(heightfield: Heightfield) {
    const { width, height } = heightfield;
    const spans = heightfield.solidSpans;
    // Merged spans leave some slots unused, so there can be fewer in the end.
    resize(spans, heightfield.slotPool.end / SPAN);
    const cells = width * height;
    const { slot, solid } = heightfield.cells.columns;
    const { span: slots } = heightfield.solidSlots.columns;
    const { min, max, ceiling, area } = spans.columns;
    let count = 0;
    for (let cell = 0; cell < cells; cell++) {
        solid[cell] = count;
        let span = slot[cell];
        while (span !== NO_SPAN) {
            const next = slots[span];
            min[count] = slots[span + SPAN_MIN];
            max[count] = slots[span + SPAN_MAX];
            area[count] = slots[span + SPAN_AREA];
            ceiling[count] = next === NO_SPAN ? MAX_HEIGHT : slots[next + SPAN_MIN];
            count++;
            span = next;
        }
    }
    solid[cells] = count;
    resize(spans, count);
});

/**
 * Makes spans walkable when there is a walkable span within `walkableClimb` just below, so that agents can step over curbs
 * and low obstacles.
 */
export const filterLowHangingWalkableObstacles = step(function filterLowHangingWalkableObstacles(
    heightfield: Heightfield,
    walkableClimb: int,
) {
    const {
        count,
        columns: { max: maxs, ceiling: ceilings, area: areas },
    } = heightfield.solidSpans;
    // The state of the span below before any change, so that marks don't move up a stack of obstacles. `NULL_AREA` for
    // the first span of a column.
    let areaBelow = NULL_AREA;
    let floorBelow = 0;
    // Without branches, because the areas are hard to predict.
    for (let i = 0; i < count; i++) {
        const area = areas[i];
        const floor = maxs[i];
        const isObstacle = +(area === NULL_AREA) & +(areaBelow !== NULL_AREA) & +(floor - floorBelow <= walkableClimb);
        areas[i] = area | (areaBelow & -isObstacle);
        // The top span of a column has nothing above it.
        areaBelow = area & -+(ceilings[i] !== MAX_HEIGHT);
        floorBelow = floor;
    }
});

/** Makes spans next to a drop higher than `walkableClimb` unwalkable. */
export const filterLedgeSpans = step(function filterLedgeSpans(
    heightfield: Heightfield,
    walkableHeight: int,
    walkableClimb: int,
) {
    const { width, height } = heightfield;
    const { solid: starts } = heightfield.cells.columns;
    const spans = heightfield.solidSpans.columns;
    for (let z = 0; z < height; z++) filterRow(starts, spans, width, height, z, walkableHeight, walkableClimb);
});

function filterRow(
    starts: Int32Array,
    solid: Heightfield['solidSpans']['columns'],
    width: int,
    height: int,
    z: int,
    walkableHeight: int,
    walkableClimb: int,
) {
    const { min: mins, max: maxs, ceiling: ceilings, area: areas } = solid;
    for (let x = 0; x < width; x++) {
        const column = x + z * width;
        const isInside = x > 0 && z > 0 && x + 1 < width && z + 1 < height;
        const end = starts[column + 1];
        spans: for (let i = starts[column]; i < end; i++) {
            if (areas[i] === NULL_AREA) continue;
            // Next to the edge of the heightfield counts as next to a drop.
            if (!isInside) {
                areas[i] = NULL_AREA;
                continue;
            }
            const floor = maxs[i];
            const ceiling = ceilings[i];
            /** the lowest ceiling that leaves enough space above this floor */
            const reach = floor + walkableHeight;
            // Without enough space above the span there is no way to a neighbour or down.
            if (ceiling < reach) continue;

            // The lowest and highest neighbour floors that can be stepped onto.
            let lowest = floor;
            let highest = floor;
            for (let dir = 0; dir < 4; dir++) {
                const other = dir === 0 ? column - 1 : dir === 1 ? column + width : dir === 2 ? column + 1 : column - width;
                let n = starts[other];
                const last = starts[other + 1];
                // There can be enough space to fall below the lowest span.
                if (n === last || mins[n] >= reach) {
                    areas[i] = NULL_AREA;
                    continue spans;
                }
                // The spans with a ceiling that is too low for this floor, which are most of the ones below it.
                while (n < last && ceilings[n] < reach) n++;

                for (; n < last; n++) {
                    const otherFloor = maxs[n];
                    if (otherFloor <= floor) {
                        // There is enough space above both, because the low ceilings are skipped. Only the first span
                        // that is left can be this low.
                        if (floor - otherFloor > walkableClimb) {
                            areas[i] = NULL_AREA;
                            continue spans;
                        }
                        if (otherFloor < lowest) lowest = otherFloor;
                    } else {
                        // The spans above are even higher.
                        if (otherFloor - floor > walkableClimb) break;
                        // There has to be enough space above the higher floor to move between the two.
                        const top = otherFloor + walkableHeight;
                        if (top <= ceiling && top <= ceilings[n] && otherFloor > highest) highest = otherFloor;
                    }
                }
            }
            // Even when the neighbours can be reached, the slope between them can be too steep.
            if (highest - lowest > walkableClimb) areas[i] = NULL_AREA;
        }
    }
}

/** Makes spans with less than `walkableHeight` of space above them unwalkable. */
export const filterWalkableLowHeightSpans = step(function filterWalkableLowHeightSpans(
    heightfield: Heightfield,
    walkableHeight: int,
) {
    const {
        count,
        columns: { max: maxs, ceiling: ceilings, area: areas },
    } = heightfield.solidSpans;
    // Without a branch, because the heights are hard to predict.
    for (let i = 0; i < count; i++) areas[i] &= -+(ceilings[i] - maxs[i] >= walkableHeight);
});
