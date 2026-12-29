import { Not, R, Self, system } from 'koota';
import { type Vec3, vec3 } from 'math';
import { NO_REF, nodeRow } from '../nav-mesh/nodes';
import { type NavMesh, navMeshOf } from '../nav-mesh/tables';
import type { QueryFilter } from '../query/filter';
import { addWallSegments, findLocalNeighbourhood } from '../query/neighbourhood';
import { POINT_END, POINT_OFF_MESH } from '../query/straight-path';
import { distanceToSegmentSqr } from '../shared/geometry';
import { avoidBody, avoidWall, MAX_AVOIDED, sampleAdaptive, startAvoidance } from './avoidance';
import { areValid, findCorners, firstOf, moveOverOffMeshConnection, takeShortcut } from './corridor';
import {
    Agent,
    AvoidedBodies,
    AvoidedWalls,
    Avoider,
    Bodies,
    Corners,
    Corridor,
    Crossing,
    CrowdScratch,
    Idle,
    Locomotion,
    MAX_CORNERS,
    MAX_WALL_POLYS,
    MAX_WALLS,
    Motion,
    NearbyBodies,
    ObstacleAvoidance,
    PathFilter,
    Separation,
    Slot,
    Steered,
    VelocitySamples,
    Walking,
    Walls,
} from './traits';

const position = vec3.create();
const target = vec3.create();
const end = vec3.create();
/** the squared distances of the walls that are kept, and where they are in `CrowdScratch.walls` */
const wallDistances = new Float64Array(16);
const wallIndices = new Int32Array(MAX_WALLS);

/** Collects the walls around agents that moved away from where that was done before. */
export const updateWalls = system((world) => {
    const navMesh = navMeshOf(world);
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
            const count = findNearestWalls(navMesh, scratch, polyCount, range, filter);
            const { segments } = walls;
            for (let i = 0; i < count; i++) {
                for (let j = 0; j < 6; j++) segments.set(i * 6 + j, found.positions[wallIndices[i] * 6 + j]);
            }
            walls.count = count;
        });
});

/** Finds the nearest walls of the first `polyCount` polygons nearby, and returns how many. */
function findNearestWalls(
    navMesh: NavMesh,
    { nearby, walls: found }: CrowdScratch,
    polyCount: number,
    range: number,
    filter: QueryFilter,
): number {
    found.length = 0;
    for (let i = 0; i < polyCount; i++) addWallSegments(navMesh, found, nodeRow(navMesh, nearby.refs[i]), filter, false);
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

/** Finds the next corners on the path of every agent, and takes shortcuts. */
export const updateCorners = system((world) => {
    const navMesh = navMeshOf(world);
    const scratch = world.get(CrowdScratch)!;
    const corners = navMesh.scratch.corners.points;
    world.query(Corners).each((next) => {
        next.count = 0;
    });
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(Corridor), R(PathFilter), Corners)
        .each((agent, corridor, filter, next) => {
            const { path } = corridor;
            corridor.position.read(position);
            corridor.target.read(target);
            const first = findCorners(navMesh, path, position, target, MAX_CORNERS);
            const count = corners.length - first;
            if (count === 0) return;
            const { positions, refs, flags } = next;
            for (let i = 0; i < count * 3; i++) positions.set(i, corners.positions[first * 3 + i]);
            for (let i = 0; i < count; i++) {
                refs.set(i, corners.refs[first + i]);
                flags.set(i, corners.flags[first + i]);
            }
            next.count = count;
            if (!agent.optimizeVisibility) return;
            const range = agent.pathOptimizationRange || agent.radius * 30;
            const seen = count > 1 ? 3 : 0;
            vec3.set(target, positions.at(seen), positions.at(seen + 1), positions.at(seen + 2));
            takeShortcut(world, scratch, path, position, target, range, filter);
        });
});

/** Starts to cross an off-mesh connection when an agent reaches it. */
export const enterOffMeshConnections = system((world) => {
    const navMesh = navMeshOf(world);
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(Corners), R(Motion), Corridor, Self)
        .each(({ radius }, { count, positions, refs, flags }, motion, corridor, agent) => {
            if (count === 0 || (flags.at(count - 1) & POINT_OFF_MESH) === 0) return;
            const dx = positions.at(count * 3 - 3) - motion.position.$0;
            const dz = positions.at(count * 3 - 1) - motion.position.$2;
            if (dx * dx + dz * dz >= radius * 2.25 * (radius * 2.25)) return;
            const connection = refs.at(count - 1);
            if (connection === NO_REF || !moveOverOffMeshConnection(end, navMesh, corridor.path, connection)) return;
            corridor.position.write(end);
            const start: Vec3 = [motion.position.$0, motion.position.$1, motion.position.$2];
            Locomotion.enter(agent, Crossing({ start, end: [end[0], end[1], end[2]], connection }));
        });
});

/** Finds the velocity of every agent for following its path. */
export const steer = system((world) => {
    world.query(R(Steered), Motion).each(({ velocity }, { desiredVelocity }) => {
        desiredVelocity.$0 = velocity.$0;
        desiredVelocity.$1 = velocity.$1;
        desiredVelocity.$2 = velocity.$2;
    });
    world.query(Not(Steered), R(Agent), R(Corners), Motion).each((agent, { count, positions, flags }, motion) => {
        const { position, desiredVelocity } = motion;
        desiredVelocity.$1 = 0;
        if (count === 0) {
            desiredVelocity.$0 = 0;
            desiredVelocity.$2 = 0;
            return;
        }
        let x = positions.$0 - position.$0;
        let z = positions.$2 - position.$2;
        if (agent.anticipateTurns) {
            const second = count > 1 ? 3 : 0;
            let nextX = positions.at(second) - position.$0;
            let nextZ = positions.at(second + 2) - position.$2;
            const length = Math.sqrt(x * x + z * z);
            const nextLength = Math.sqrt(nextX * nextX + nextZ * nextZ);
            if (nextLength > 0.001) {
                nextX *= 1 / nextLength;
                nextZ *= 1 / nextLength;
            }
            x -= nextX * length * 0.5;
            z -= nextZ * length * 0.5;
        }

        // Slow down at the end of the path.
        const slowDownRadius = agent.radius * 2;
        let toEnd = slowDownRadius;
        if ((flags.at(count - 1) & POINT_END) !== 0) {
            const dx = position.$0 - positions.at(count * 3 - 3);
            const dz = position.$2 - positions.at(count * 3 - 1);
            toEnd = Math.min(toEnd, Math.sqrt(dx * dx + dz * dz));
        }
        const lengthSqr = x * x + z * z;
        const inverse = lengthSqr > 0 ? 1 / Math.sqrt(lengthSqr) : 0;
        const slow = toEnd / slowDownRadius;
        desiredVelocity.$0 = x * inverse * agent.maxSpeed * slow;
        desiredVelocity.$2 = z * inverse * agent.maxSpeed * slow;
    });
});

/** Changes the velocity of agents to keep a distance from others. */
export const separate = system((world) => {
    const { position: positions, nearby: ranges } = world.get(Bodies)!.columns;
    const { body: neighbours } = world.get(NearbyBodies)!.columns;
    world
        .query(Not(Steered), R(Separation), R(Agent), R(Slot), Motion)
        .each(({ weight }, { collisionQueryRange: range, maxSpeed }, { index: slot }, { position, desiredVelocity }) => {
            const first = ranges[slot * 2];
            const end = ranges[slot * 2 + 1];
            if (first === end) return;
            const x = position.$0;
            const z = position.$2;
            const inverseRange = 1 / range;
            let pushX = 0;
            let pushZ = 0;
            let count = 0;
            for (let i = first; i < end; i++) {
                const body = neighbours[i] * 3;
                const dx = x - positions[body];
                const dz = z - positions[body + 2];
                const distanceSqr = dx * dx + dz * dz;
                if (distanceSqr < 0.00001 || distanceSqr > range * range) continue;
                const distance = Math.sqrt(distanceSqr);
                const relative = distance * inverseRange;
                const push = (weight * (1 - relative * relative)) / distance;
                pushX += dx * push;
                pushZ += dz * push;
                count++;
            }
            if (count === 0) return;
            const share = 1 / count;
            const velocityY = desiredVelocity.$1;
            let velocityX = desiredVelocity.$0 + pushX * share;
            let velocityZ = desiredVelocity.$2 + pushZ * share;
            const speedSqr = velocityX * velocityX + velocityY * velocityY + velocityZ * velocityZ;
            const maxSqr = maxSpeed * maxSpeed;
            if (speedSqr > maxSqr && speedSqr > 0) {
                const scale = Math.sqrt(maxSqr / speedSqr);
                velocityX *= scale;
                velocityZ *= scale;
            }
            desiredVelocity.$0 = velocityX;
            desiredVelocity.$2 = velocityZ;
        });
});

const velocity = vec3.create();

/** Copies the desired velocities to the bodies, for agents that avoid each other. */
export const shareVelocities = system((world) => {
    if (world.query(Slot).length === 0) return;
    const { desiredVelocity: shared } = world.get(Bodies)!.columns;
    world.query(R(Slot), Motion).each(({ index: slot }, { desiredVelocity, newVelocity }) => {
        shared[slot * 3] = newVelocity.$0 = desiredVelocity.$0;
        shared[slot * 3 + 1] = newVelocity.$1 = desiredVelocity.$1;
        shared[slot * 3 + 2] = newVelocity.$2 = desiredVelocity.$2;
    });
});

/** Changes the velocity of agents that would run into others or a wall. */
export const avoidObstacles = system((world) => {
    if (world.query(ObstacleAvoidance).length === 0) return;
    const all = world.get(Bodies)!.columns;
    const { nearby: ranges } = all;
    const { body: neighbours, distanceSqr: distancesSqr } = world.get(NearbyBodies)!.columns;
    const avoider = world.get(Avoider)!.columns;
    const bodies = world.get(AvoidedBodies)!.columns;
    const avoidedWalls = world.get(AvoidedWalls)!.columns;
    const samples = world.get(VelocitySamples)!.columns;
    world
        .query(Walking, R(ObstacleAvoidance), R(Slot), R(Agent), R(Walls), Motion)
        .each((weights, { index: slot }, { maxSpeed }, { count, segments }, { position, newVelocity }) => {
            startAvoidance(all, avoider, slot);
            const first = ranges[slot * 2];
            const end = ranges[slot * 2 + 1];
            // Only the nearest ones.
            if (end - first > MAX_AVOIDED) sortByDistance(neighbours, distancesSqr, first, end);
            for (let i = first; i < Math.min(end, first + MAX_AVOIDED); i++) avoidBody(all, avoider, bodies, neighbours[i]);

            const x = position.$0;
            const z = position.$2;
            for (let i = 0; i < count * 6; i += 6) {
                const ax = segments.at(i);
                const az = segments.at(i + 2);
                const bx = segments.at(i + 3);
                const bz = segments.at(i + 5);
                // Only walls that face the agent.
                if ((x - ax) * (bz - az) - (z - az) * (bx - ax) >= 0) avoidWall(avoider, avoidedWalls, ax, az, bx, bz);
            }
            sampleAdaptive(
                avoider,
                bodies,
                avoidedWalls,
                samples,
                velocity,
                maxSpeed,
                weights,
                weights.divisions,
                weights.rings,
                weights.depth,
            );
            newVelocity.write(velocity);
        });
});

/** Sorts the neighbours of an agent, nearest first. */
function sortByDistance(neighbours: Int32Array, distancesSqr: Float64Array, first: number, end: number) {
    for (let i = first + 1; i < end; i++) {
        const neighbour = neighbours[i];
        const distance = distancesSqr[i];
        let place = i;
        while (place > first && distancesSqr[place - 1] > distance) {
            neighbours[place] = neighbours[place - 1];
            distancesSqr[place] = distancesSqr[place - 1];
            place--;
        }
        neighbours[place] = neighbour;
        distancesSqr[place] = distance;
    }
}
