import { NULL_AREA } from '../input-mesh/config';
import type { int } from '../shared/integers';

/** Find distances to unwalkable spans and edges. Each straight step costs two and each diagonal step costs three. */
export function findDistancesToBoundary(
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

/** Completes the distance field from the last span to the first. Optionally erodes the walkable area. */
export function spreadDistancesBackwards(
    count: int,
    area: Uint8Array,
    neighbours: Int32Array,
    distances: Float64Array,
    minDistance = 0,
) {
    let previous = 0xffff;
    for (let i = count - 1; i > 0; i--) {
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
        // Erosion can clear the area as soon as the final distance is known.
        if (minDistance > 0) area[i] &= -+(previous >= minDistance);
    }
}
