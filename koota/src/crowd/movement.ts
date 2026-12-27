import { Or, R, Self, system } from 'koota';
import { vec3 } from 'math';
import { columnsOf } from '../shared/tables';
import { firstOf, movePosition, resetPath } from './corridor';
import {
    Agent,
    Body,
    Corridor,
    Crossing,
    CrowdScratch,
    Idle,
    Locomotion,
    Motion,
    NearbyBody,
    PathFilter,
    Slot,
    Steered,
    Walking,
} from './traits';

/** Seconds to cross an off-mesh connection. */
const CROSSING_DURATION = 0.5;
const COLLISION_ITERATIONS = 4;
const COLLISION_RESOLVE_FACTOR = 0.7;

const start = vec3.create();
const goal = vec3.create();

/** Speeds agents up or slows them down, and moves them. */
export const integrate = system((world, dt: number) => {
    world.query(Walking, R(Agent), Motion).each(({ maxAcceleration }, { position, velocity, newVelocity }) => {
        const maxChange = maxAcceleration * dt;
        let x = newVelocity.$0 - velocity.$0;
        let y = newVelocity.$1 - velocity.$1;
        let z = newVelocity.$2 - velocity.$2;
        const change = Math.sqrt(x * x + y * y + z * z);
        if (change > maxChange) {
            const scale = maxChange / change;
            x *= scale;
            y *= scale;
            z *= scale;
        }
        x += velocity.$0;
        y += velocity.$1;
        z += velocity.$2;
        if (Math.sqrt(x * x + y * y + z * z) > 0.0001) {
            position.$0 += x * dt;
            position.$1 += y * dt;
            position.$2 += z * dt;
        } else {
            x = 0;
            y = 0;
            z = 0;
        }
        velocity.$0 = x;
        velocity.$1 = y;
        velocity.$2 = z;
    });
});

/** Pushes overlapping agents apart. */
export const resolveCollisions = system((world) => {
    const count = world.query(Slot).length;
    if (count === 0) return;
    const {
        position: positions,
        desiredVelocity: desired,
        radius: radii,
        isWalking,
        nearby: ranges,
        displacement: displacements,
    } = columnsOf(world, Body);
    world.query(R(Slot), R(Motion), Self).each(({ index: slot }, { position }, agent) => {
        positions[slot * 3] = position.$0;
        positions[slot * 3 + 1] = position.$1;
        positions[slot * 3 + 2] = position.$2;
        isWalking[slot] = +agent.has(Walking);
    });
    const { body: neighbours } = columnsOf(world, NearbyBody);
    for (let iteration = 0; iteration < COLLISION_ITERATIONS; iteration++) {
        for (let slot = 0; slot < count; slot++) {
            const x = positions[slot * 3];
            const z = positions[slot * 3 + 2];
            const radius = radii[slot];
            let displacementX = 0;
            let displacementZ = 0;
            let hits = 0;
            // Agents that just entered an off-mesh connection push others, but aren't pushed.
            const end = isWalking[slot] === 1 ? ranges[slot * 2 + 1] : 0;
            for (let i = ranges[slot * 2]; i < end; i++) {
                const neighbour = neighbours[i];
                let dx = x - positions[neighbour * 3];
                let dz = z - positions[neighbour * 3 + 2];
                const distanceSqr = dx * dx + dz * dz;
                const reach = radius + radii[neighbour];
                if (distanceSqr > reach * reach) continue;
                const distance = Math.sqrt(distanceSqr);
                let push = 0.01;
                if (distance < 0.0001) {
                    // On top of each other. Step to different sides.
                    const side = slot > neighbour ? 1 : -1;
                    dx = -desired[slot * 3 + 2] * side;
                    dz = desired[slot * 3] * side;
                } else {
                    push = (1 / distance) * ((reach - distance) * 0.5) * COLLISION_RESOLVE_FACTOR;
                }
                displacementX += dx * push;
                displacementZ += dz * push;
                hits++;
            }
            displacements[slot * 2] = hits > 0 ? displacementX * (1 / hits) : 0;
            displacements[slot * 2 + 1] = hits > 0 ? displacementZ * (1 / hits) : 0;
        }
        for (let slot = 0; slot < count; slot++) {
            positions[slot * 3] += displacements[slot * 2];
            positions[slot * 3 + 2] += displacements[slot * 2 + 1];
        }
    }
});

/** Moves agents back onto the nav mesh. */
export const updateCorridors = system((world) => {
    if (world.query(Slot).length === 0) return;
    const scratch = world.get(CrowdScratch)!;
    const { position: positions } = columnsOf(world, Body);
    world.query(Walking, R(Slot), Corridor, R(PathFilter), Motion).each(({ index: slot }, { position, path }, filter, motion) => {
        vec3.fromBuffer(goal, positions, slot * 3);
        position.read(start);
        movePosition(world, scratch, path, start, goal, filter);
        position.write(start);
        motion.position.write(start);
    });
    // Without a path, the corridor is only where the agent is.
    world
        .query(Walking, Or(Idle, Steered), Corridor)
        .select(Corridor)
        .each(({ position, target, path }) => {
            position.read(start);
            target.write(start);
            resetPath(path, firstOf(path));
        });
});

/** Moves agents over off-mesh connections. */
export const crossOffMeshConnections = system((world, dt: number) => {
    world
        .query(Crossing, R(Agent), Motion, Self)
        .each((crossing, { autoTraverseOffMeshConnections }, { position, velocity, desiredVelocity }, agent) => {
            if (!autoTraverseOffMeshConnections) return;
            crossing.time += dt;
            const { start, end } = crossing;
            const isDone = crossing.time >= CROSSING_DURATION;
            const t = crossing.time / CROSSING_DURATION;
            for (let i = 0; i < 3; i++) {
                position.set(i, isDone ? end.at(i) : start.at(i) + t * (end.at(i) - start.at(i)));
                velocity.set(i, 0);
                desiredVelocity.set(i, 0);
            }
            if (isDone) Locomotion.enter(agent, Walking);
        });
});
