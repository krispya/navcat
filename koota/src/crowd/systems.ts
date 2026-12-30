import { type Entity, Not, Or, R, Self, system } from 'koota';
import { type Vec3, vec3 } from 'math';
import { Agent, AgentOrder, Bodies, Crossing, Locomotion, Motion, OffNavMesh, Slot, Walking } from '../agents/traits';
import { createNearestPoly, findNearestPoly } from '../nav-mesh/closest';
import { NO_REF, nodeRow } from '../nav-mesh/nodes';
import { NavMesh } from '../nav-mesh/traits';
import { canEnter } from '../nav-mesh/traversal';
import { openMemory } from '../query/memory';
import { findLocalNeighbourhood } from '../query/neighbourhood';
import { POINT_END, POINT_OFF_MESH } from '../query/straight-path';
import {
    areValid,
    findCorners,
    firstOf,
    fixStart,
    isPathValid,
    lastOf,
    moveOverOffMeshConnection,
    movePosition,
    optimizePath,
    resetPath,
    takeShortcut,
} from './corridor';
import { continuePath, startPath } from './planning';
import {
    Corners,
    Corridor,
    Crowd,
    CrowdScratch,
    Following,
    Idle,
    Lost,
    MAX_CORNERS,
    MAX_WALL_POLYS,
    Navigation,
    PathFilter,
    PathOptions,
    Requested,
    Steered,
    Target,
    Waiting,
    Walls,
} from './traits';
import { findNearestWalls } from './walls';

/** How many nodes of a corridor are checked for changes to the nav mesh. */
const CHECK_LOOK_AHEAD = 10;
/** Agents that can't reach their target try again after this many seconds. */
const REPLAN_DELAY = 1;
/** Seconds between two attempts to find a shorter path nearby. */
const OPTIMIZE_TOPOLOGY_DELAY = 0.5;

const position = vec3.create();
const target = vec3.create();
const nearest = createNearestPoly();

/** Finds a new place or path for agents after the nav mesh changed. */
export const checkPaths = system((world, dt: number) => {
    const navMesh = world.get(NavMesh)!;
    const { maxAgentRadius } = world.get(Crowd)!;
    const halfExtents = vec3.fromValues(maxAgentRadius, maxAgentRadius, maxAgentRadius);
    world
        .query(Walking, Target, Corridor, R(PathFilter), Motion, Walls, Self)
        .each((goal, corridor, filter, motion, walls, agent) => {
            const { path } = corridor;
            goal.pathTime += dt;
            let isReplan = false;
            if (nodeRow(navMesh, firstOf(path)) === -1) {
                walls.count = 0;
                walls.polyCount = 0;
                motion.position.read(position);
                if (!findNearestPoly(nearest, world, position, halfExtents, filter)) {
                    Locomotion.enter(agent, OffNavMesh);
                    corridor.position.write(position);
                    corridor.target.write(position);
                    resetPath(path, NO_REF);
                    return;
                }
                fixStart(path, nearest.ref);
                corridor.position.write(nearest.position);
                motion.position.write(nearest.position);
                isReplan = true;
            }
            if (agent.has(Idle) || agent.has(Steered)) return;

            const goalRow = nodeRow(navMesh, goal.ref);
            const canEnterGoal =
                goalRow !== -1 && canEnter(navMesh, goalRow, filter.includeFlags, filter.excludeFlags, filter.passes);
            if (!agent.has(Lost) && !canEnterGoal) {
                goal.position.read(target);
                if (!findNearestPoly(nearest, world, target, halfExtents, filter)) {
                    Navigation.enter(agent, Idle);
                    goal.ref = NO_REF;
                    motion.position.read(position);
                    corridor.position.write(position);
                    corridor.target.write(position);
                    resetPath(path, NO_REF);
                    return;
                }
                goal.ref = nearest.ref;
                goal.position.write(nearest.position);
                isReplan = true;
            }

            if (!isPathValid(navMesh, path, CHECK_LOOK_AHEAD, filter)) isReplan = true;
            const endsEarly = path.length < CHECK_LOOK_AHEAD && lastOf(path) !== goal.ref;
            if (agent.has(Following) && endsEarly && goal.pathTime > REPLAN_DELAY) isReplan = true;
            if (isReplan) Navigation.enter(agent, Requested({ isReplan: true }));
        });
});

/** Optimizes the path of the agent that waited the longest. */
export const optimizeTopology = system((world, dt: number) => {
    let longest: Entity | null = null;
    let longestTime = 0;
    let longestOrder = 0;
    world
        .query(Walking, Not(Idle), Not(Steered), Target, R(PathOptions), R(AgentOrder), Self)
        .each((goal, { optimizeTopology }, { order }, agent) => {
            if (!optimizeTopology) return;
            goal.optimizeTime += dt;
            const time = goal.optimizeTime;
            if (time < OPTIMIZE_TOPOLOGY_DELAY) return;
            if (longest === null || time > longestTime || (time === longestTime && order < longestOrder)) {
                longest = agent;
                longestTime = time;
                longestOrder = order;
            }
        });
    if (longest === null) return;
    const agent = longest as Entity;
    const { position: start, target: end, path } = agent.get(Corridor)!;
    optimizePath(world, world.get(CrowdScratch)!, path, start as Vec3, end as Vec3, agent.get(PathFilter)!);
    agent.set(Target, { optimizeTime: 0 });
});

/** Looks for the paths of agents with a new target, and continues the longer searches. */
export const findPaths = system((world, dt: number) => {
    world.query(Target, Waiting).each((goal) => {
        goal.pathTime += dt;
    });
    // Searches change the state of the agents, which a walk would hold back. So these are loops over lists.
    for (const agent of world.query(Target, Requested, Not(OffNavMesh)).toArray()) startPath(world, agent);
    // Agents that waited the longest go first.
    const waiting = world.query(Target, Waiting).toArray().sort(byTurn);
    const { maxIterationsPerAgent, maxIterationsPerUpdate } = world.get(Crowd)!;
    let remaining = maxIterationsPerUpdate;
    for (const agent of waiting) {
        if (remaining === 0) break;
        remaining -= continuePath(world, agent, Math.min(remaining, maxIterationsPerAgent));
    }
});

function byTurn(a: Entity, b: Entity): number {
    return b.get(Target)!.pathTime - a.get(Target)!.pathTime || a.get(AgentOrder)!.order - b.get(AgentOrder)!.order;
}

/** Collects the walls around agents that moved away from where that was done before. */
export const updateWalls = system((world) => {
    const memory = openMemory(world);
    const { navMesh } = memory;
    const scratch = world.get(CrowdScratch)!;
    const { nearby, walls: found, nearestWalls } = scratch;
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
            const count = findNearestWalls(memory, scratch, position, polyCount, range, filter);
            const { segments } = walls;
            for (let i = 0; i < count; i++) {
                for (let j = 0; j < 6; j++) segments.set(i * 6 + j, found.positions[nearestWalls[i] * 6 + j]);
            }
            walls.count = count;
        });
});

/** Finds the next corners on the path of every agent, and takes shortcuts. */
export const updateCorners = system((world) => {
    const navMesh = world.get(NavMesh)!;
    const scratch = world.get(CrowdScratch)!;
    const corners = scratch.corners.points;
    world.query(Corners).each((next) => {
        next.count = 0;
    });
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(PathOptions), R(Corridor), R(PathFilter), Corners)
        .each(({ radius }, options, corridor, filter, next) => {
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
            if (!options.optimizeVisibility) return;
            const range = options.pathOptimizationRange || radius * 30;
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
    world.query(Not(Steered), R(Agent), R(PathOptions), R(Corners), Motion).each((agent, options, next, motion) => {
        const { count, positions, flags } = next;
        const { position, desiredVelocity } = motion;
        desiredVelocity.$1 = 0;
        if (count === 0) {
            desiredVelocity.$0 = 0;
            desiredVelocity.$2 = 0;
            return;
        }
        let x = positions.$0 - position.$0;
        let z = positions.$2 - position.$2;
        if (options.anticipateTurns) {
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

/** Seconds to cross an off-mesh connection. */
const CROSSING_DURATION = 0.5;

const end = vec3.create();

/** Starts to cross an off-mesh connection when an agent reaches it. */
export const enterOffMeshConnections = system((world) => {
    const navMesh = world.get(NavMesh)!;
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

/** Moves agents over off-mesh connections. */
export const crossOffMeshConnections = system((world, dt: number) => {
    world
        .query(Crossing, R(PathOptions), Motion, Self)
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

const start = vec3.create();
const goal = vec3.create();

/** Moves agents back onto the nav mesh. */
export const updateCorridors = system((world) => {
    if (world.query(Slot).length === 0) return;
    const scratch = world.get(CrowdScratch)!;
    const { position: positions } = world.get(Bodies)!.columns;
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
