import { R, system } from 'koota';
import { vec3 } from 'math';
import type { QueryFilter } from '../../nav-mesh/filter';
import { nodeRow } from '../../nav-mesh/nodes';
import { openMemory } from '../../query/memory';
import { addWallSegments, findLocalNeighbourhood } from '../../query/neighbourhood';
import type { QueryMemory } from '../../query/traits';
import { distanceToSegmentSqr } from '../../shared/geometry';
import { areValid, firstOf } from '../corridor';
import { Agent, Corridor, CrowdScratch, MAX_WALL_POLYS, MAX_WALLS, Motion, PathFilter, Walking, Walls } from '../traits';

const position = vec3.create();
/** the squared distances of the walls that are kept, and where they are in `CrowdScratch.walls` */
const wallDistances = new Float64Array(16);
const wallIndices = new Int32Array(MAX_WALLS);

/** Collects the walls around agents that moved away from where that was done before. */
export const updateWalls = system((world) => {
    const memory = openMemory(world);
    const { navMesh } = memory;
    const scratch = world.get(CrowdScratch)!;
    const { nearby, walls: found } = scratch;
    world
        .query(Walking, R(Motion), R(Agent), Walls, R(Corridor), R(PathFilter))
        .each((motion, { collisionQueryRange: range }, walls, { path }, filter) => {
            const { center, polys } = walls;
            const dx = center.$0 - motion.position.$0;
            const dy = center.$1 - motion.position.$1;
            const dz = center.$2 - motion.position.$2;
            const isNear = !(Math.sqrt(dx * dx + dy * dy + dz * dz) > range * 0.25);
            if (isNear && walls.polyCount > 0 && areValid(navMesh, polys.array, polys.offset, walls.polyCount, filter)) return;

            motion.position.read(position);
            center.write(position);
            walls.count = 0;
            walls.polyCount = 0;
            if (!findLocalNeighbourhood(nearby, world, firstOf(path), position, range, filter)) return;
            const polyCount = Math.min(nearby.length, MAX_WALL_POLYS);
            for (let i = 0; i < polyCount; i++) polys.set(i, nearby.refs[i]);
            walls.polyCount = polyCount;
            const count = findNearestWalls(memory, scratch, polyCount, range, filter);
            const { segments } = walls;
            for (let i = 0; i < count; i++) {
                for (let j = 0; j < 6; j++) segments.set(i * 6 + j, found.positions[wallIndices[i] * 6 + j]);
            }
            walls.count = count;
        });
});

/** Finds the nearest walls of the first `polyCount` polygons nearby, and returns how many. */
function findNearestWalls(
    memory: QueryMemory,
    { nearby, walls: found }: CrowdScratch,
    polyCount: number,
    range: number,
    filter: QueryFilter,
): number {
    found.length = 0;
    for (let i = 0; i < polyCount; i++) {
        addWallSegments(memory, found, nodeRow(memory.navMesh, nearby.refs[i]), filter, false);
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
            wallIndices[j] = wallIndices[j - 1];
        }
        wallDistances[place] = distance;
        wallIndices[place] = i;
    }
    return count;
}
