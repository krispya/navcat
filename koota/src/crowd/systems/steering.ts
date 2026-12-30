import { Not, R, system } from 'koota';
import { vec3 } from 'math';
import { NavMesh } from '../../nav-mesh/traits';
import { POINT_END } from '../../query/straight-path';
import { findCorners, takeShortcut } from '../corridor';
import {
    Agent,
    Bodies,
    Corners,
    Corridor,
    CrowdScratch,
    Idle,
    MAX_CORNERS,
    Motion,
    NearbyBodies,
    PathFilter,
    Separation,
    Slot,
    Steered,
    Walking,
} from '../traits';

const position = vec3.create();
const target = vec3.create();

/** Finds the next corners on the path of every agent, and takes shortcuts. */
export const updateCorners = system((world) => {
    const navMesh = world.get(NavMesh)!;
    const scratch = world.get(CrowdScratch)!;
    const corners = scratch.corners.points;
    world.query(Corners).each((next) => {
        next.count = 0;
    });
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(Corridor), R(PathFilter), Corners)
        .each((agent, corridor, filter, next) => {
            const { path } = corridor;
            corridor.position.read(position);
            corridor.target.read(target);
            const first = findCorners(navMesh, scratch, path, position, target, MAX_CORNERS);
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
