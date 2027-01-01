import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { QueryFilter } from '../nav-mesh/filter';
import { nodeRow } from '../nav-mesh/nodes';
import { addWallSegments, type WallSegments } from '../query/neighbourhood';
import { distanceToSegmentSqr } from '../shared/geometry';
import type { RefList } from '../shared/lists';
import { MAX_WALLS } from './traits';

/** Which of the walls that were found are the nearest to an agent, nearest first, and how far they are. */
export const nearestWalls = new Int32Array(MAX_WALLS);
const wallDistances = new Float64Array(MAX_WALLS);

/**
 * Finds the walls of the first `polyCount` polygons of `nearby` that are the nearest to a position, and puts all of their walls in
 * `found`. Returns how many there are, and their indices are in `nearestWalls`.
 */
export function findNearestWalls(
    world: World,
    nearby: RefList,
    found: WallSegments,
    position: Vec3,
    polyCount: number,
    range: number,
    filter: QueryFilter,
): number {
    found.length = 0;
    for (let i = 0; i < polyCount; i++) {
        addWallSegments(world, found, nodeRow(world, nearby.refs[i]), filter, false);
    }
    const { positions } = found;
    let count = 0;
    for (let i = 0; i < found.length; i++) {
        const at = i * 6;
        const distance = distanceToSegmentSqr(
            position[0],
            position[2],
            positions[at],
            positions[at + 2],
            positions[at + 3],
            positions[at + 5],
        );
        if (distance > range * range) continue;
        let place = 0;
        while (place < count && distance > wallDistances[place]) place++;
        if (place === MAX_WALLS) continue;
        if (count < MAX_WALLS) count++;
        for (let j = count - 1; j > place; j--) {
            wallDistances[j] = wallDistances[j - 1];
            nearestWalls[j] = nearestWalls[j - 1];
        }
        wallDistances[place] = distance;
        nearestWalls[place] = i;
    }
    return count;
}
