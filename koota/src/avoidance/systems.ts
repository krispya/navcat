import { Not, R, system } from 'koota';
import { vec3 } from 'math';
import { Agent, Bodies, Motion, NearbyBodies, Slot, Walking } from '../agents/traits';
import { Steered, Walls } from '../crowd/traits';
import { AvoidedBodies, AvoidedWalls, Avoider, ObstacleAvoidance, Separation, VelocitySamples } from './traits';
import { avoidBody, avoidWall, MAX_AVOIDED, reserveAvoidance, sampleAdaptive, startAvoidance } from './velocity-search';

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
    reserveAvoidance(world);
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
