import type { World } from 'koota';
import type { int } from '../shared/integers';
import { columnsOf, overTables } from '../shared/tables';
import { MAX_HEIGHT, NULL_AREA } from './common';
import { Cell, Heightfield, SolidSpan } from './traits';

/**
 * Makes spans walkable when there is a walkable span within `walkableClimb` just below, so that agents can step over curbs
 * and low obstacles.
 */
export function filterLowHangingWalkableObstacles(world: World, walkableClimb: number) {
    const { width, height } = world.get(Heightfield)!;
    const { solid } = columnsOf(world, Cell);
    const { filterLowHanging } = filterLoops(world);
    for (let z = 0; z < height; z++) filterLowHanging(solid[z * width], solid[(z + 1) * width], walkableClimb);
}

/** Makes spans next to a drop higher than `walkableClimb` unwalkable. */
export function filterLedgeSpans(world: World, walkableHeight: number, walkableClimb: number) {
    const { width, height } = world.get(Heightfield)!;
    const { filterLedges } = filterLoops(world);
    for (let z = 0; z < height; z++) filterLedges(width, height, z, walkableHeight, walkableClimb);
}

/** Makes spans with less than `walkableHeight` of space above them unwalkable. */
export function filterWalkableLowHeightSpans(world: World, walkableHeight: number) {
    const { width, height } = world.get(Heightfield)!;
    const { solid } = columnsOf(world, Cell);
    const { filterLowHeight } = filterLoops(world);
    for (let z = 0; z < height; z++) filterLowHeight(solid[z * width], solid[(z + 1) * width], walkableHeight);
}

const filterLoops = overTables(
    [Cell, SolidSpan],
    ({ solid: starts }, { min: mins, max: maxs, ceiling: ceilings, area: areas }) => {
        /** Filters the spans from `start` up to `end`, which are whole columns. */
        function filterLowHanging(start: int, end: int, walkableClimb: int) {
            // The state of the span below before any change, so that marks don't move up a stack of obstacles. `NULL_AREA` for
            // the first span of a column.
            let areaBelow = NULL_AREA;
            let floorBelow = 0;
            // Without branches, because the areas are hard to predict.
            for (let i = start; i < end; i++) {
                const area = areas[i];
                const floor = maxs[i];
                const isObstacle = +(area === NULL_AREA) & +(areaBelow !== NULL_AREA) & +(floor - floorBelow <= walkableClimb);
                areas[i] = area | (areaBelow & -isObstacle);
                // The top span of a column has nothing above it.
                areaBelow = area & -+(ceilings[i] !== MAX_HEIGHT);
                floorBelow = floor;
            }
        }

        /** Filters the row `z`. */
        function filterLedges(width: int, height: int, z: int, walkableHeight: int, walkableClimb: int) {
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
                        const other =
                            dir === 0 ? column - 1 : dir === 1 ? column + width : dir === 2 ? column + 1 : column - width;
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

        function filterLowHeight(start: int, end: int, walkableHeight: int) {
            // Without a branch, because the heights are hard to predict.
            for (let i = start; i < end; i++) areas[i] &= -+(ceilings[i] - maxs[i] >= walkableHeight);
        }

        return { filterLowHanging, filterLedges, filterLowHeight };
    },
);
