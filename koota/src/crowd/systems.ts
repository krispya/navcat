import { type Entity, Index, Not, Or, R, Self, system } from 'koota';
import { vec3 } from 'math';
import { createNearestPoly, findNearestPoly } from '../nav-mesh/closest';
import { NO_REF, nodeRow } from '../nav-mesh/nodes';
import { passesFilter } from '../nav-mesh/traversal';
import { reserveMemory } from '../query/memory';
import { createWallSegments, findLocalNeighbourhood } from '../query/neighbourhood';
import { createStraightPath, POINT_END, POINT_OFF_MESH } from '../query/straight-path';
import { PathFilter } from '../query/traits';
import { createRefList } from '../shared/lists';
import { createRows, f64, i32, resize } from '../shared/rows';
import { reserve } from '../shared/tables';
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
    Agent,
    AgentOrder,
    Bodies,
    Corners,
    Corridor,
    Crossing,
    Crowd,
    Following,
    Idle,
    Locomotion,
    Lost,
    MAX_CORNERS,
    MAX_WALL_POLYS,
    Motion,
    Navigation,
    NearbyBodies,
    OffNavMesh,
    PathOptions,
    Requested,
    Slot,
    Steered,
    Target,
    Waiting,
    Walking,
    Walls,
} from './traits';
import { findNearestWalls, nearestWalls } from './walls';

/** How many nodes of a corridor are checked for changes to the nav mesh. */
const CHECK_LOOK_AHEAD = 10;
/** Agents that can't reach their target try again after this many seconds. */
const REPLAN_DELAY = 1;
/** Seconds between two attempts to find a shorter path nearby. */
const OPTIMIZE_TOPOLOGY_DELAY = 0.5;

const position = vec3.create();
const target = vec3.create();
const nearest = createNearestPoly();
/** the polygons around an agent, and their walls */
const nearby = createRefList();
const found = createWallSegments();
/** the next corners on the path of an agent */
const nextCorners = createStraightPath();
const corners = nextCorners.points;

const byOrder = ({ order }: Readonly<{ order: number }>) => order;

/** Gives every agent a slot, which is the row of its `Bodies`: its place when the agents are sorted by the order they were added in. */
export const assignSlots = system((world) => {
    const agents = world.query(AgentOrder, Slot);
    world.get(Bodies)!.resize(agents.length);
    if (agents.length === 0) return;
    // Agents are in more than one table when they have different traits, and move when another one is removed.
    agents
        .sortBy(AgentOrder, byOrder)
        .select(Index, Slot)
        .each((index, slot) => {
            slot.index = index;
        });
});

/** Finds a new place or path for agents after the nav mesh changed. */
export const checkPaths = system((world, dt: number) => {
    const { maxAgentRadius } = world.get(Crowd)!;
    const halfExtents = vec3.fromValues(maxAgentRadius, maxAgentRadius, maxAgentRadius);
    world
        .query(Walking, Target, Corridor, R(PathFilter), Motion, Walls, Self)
        .each((goal, corridor, filter, motion, walls, agent) => {
            const { path } = corridor;
            goal.pathTime += dt;
            let isReplan = false;
            if (nodeRow(world, firstOf(path)) === -1) {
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

            const goalRow = nodeRow(world, goal.ref);
            const canEnterGoal = goalRow !== -1 && passesFilter(world, goalRow, filter);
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

            if (!isPathValid(world, path, CHECK_LOOK_AHEAD, filter)) isReplan = true;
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
    optimizePath(world, path, start, end, agent.get(PathFilter)!);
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

/** Leaves enough space for the slot in the key of an agent. */
const SLOTS = 2 ** 21;

/** A body in the grid that finds the ones near each other, sorted by cell. An update fills and reads them in one go. */
const gridBodies = createRows({
    cell: f64,
    body: i32,
    position: [f64, 3],
    height: f64,
});

/** Copies the bodies, and finds the ones near each other with a grid. */
export const findNeighbours = system((world) => {
    const { count, columns: bodies } = world.get(Bodies)!;
    if (count === 0) return;
    const { position, velocity, radius, height, queryRange, nearby: ranges } = bodies;
    resize(gridBodies, count);
    const { cell: cells, body: slots, position: gridPositions, height: gridHeights } = gridBodies.columns;
    ranges.fill(0, 0, count * 2);

    let walkingCount = 0;
    world.query(R(Motion), R(Agent), R(Slot), Self).each((motion, size, { index: slot }, agent) => {
        position[slot * 3] = motion.position.$0;
        position[slot * 3 + 1] = motion.position.$1;
        position[slot * 3 + 2] = motion.position.$2;
        velocity[slot * 3] = motion.velocity.$0;
        velocity[slot * 3 + 1] = motion.velocity.$1;
        velocity[slot * 3 + 2] = motion.velocity.$2;
        radius[slot] = size.radius;
        height[slot] = size.height;
        queryRange[slot] = size.collisionQueryRange;
        if (agent.has(Walking)) slots[walkingCount++] = slot;
    });
    // Koota keeps a total that a walk counts in a field of an object, and what its callback assigns in the closure. The loops
    // below only read locals: V8 would read those again for every agent in a cell.
    const walking = walkingCount;
    let minX = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let cellSize = 0;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        minX = Math.min(minX, position[slot * 3]);
        minZ = Math.min(minZ, position[slot * 3 + 2]);
        maxX = Math.max(maxX, position[slot * 3]);
        cellSize = Math.max(cellSize, queryRange[slot]);
    }
    if (cellSize < 0.01) return;

    // Sort the agents by cell and slot. The cells are as large as the largest range, so everything in range is in the
    // cells around an agent.
    const width = Math.ceil((maxX - minX) / cellSize) + 1;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        const x = Math.trunc((position[slot * 3] - minX) / cellSize);
        const z = Math.trunc((position[slot * 3 + 2] - minZ) / cellSize);
        cells[i] = (z * width + x) * SLOTS + slot;
    }
    cells.subarray(0, walking).sort();
    for (let i = 0; i < walking; i++) {
        const cell = Math.floor(cells[i] / SLOTS);
        const slot = cells[i] - cell * SLOTS;
        cells[i] = cell;
        slots[i] = slot;
        gridPositions[i * 3] = position[slot * 3];
        gridPositions[i * 3 + 1] = position[slot * 3 + 1];
        gridPositions[i * 3 + 2] = position[slot * 3 + 2];
        gridHeights[i] = height[slot];
    }

    let found = 0;
    const nearbyBodies = world.get(NearbyBodies)!;
    let { body: nearby, distanceSqr: distances } = nearbyBodies.columns;
    let firstRowStart = 0;
    let secondRowStart = 0;
    let thirdRowStart = 0;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        const x = gridPositions[i * 3];
        const y = gridPositions[i * 3 + 1];
        const z = gridPositions[i * 3 + 2];
        const ownHeight = gridHeights[i];
        const rangeSqr = queryRange[slot] * queryRange[slot];
        const column = Math.trunc((x - minX) / cellSize);
        const left = cells[i] - Math.min(column, 1);
        const right = cells[i] + Math.min(width - 1 - column, 1);
        if (reserve(nearbyBodies, found + walking)) ({ body: nearby, distanceSqr: distances } = nearbyBodies.columns);
        ranges[slot * 2] = found;
        for (let row = 0; row < 3; row++) {
            // The agents are visited in the order of the grid, so the start of a row of cells only moves forward.
            const firstCell = left + (row - 1) * width;
            const lastCell = right + (row - 1) * width;
            let j = row === 0 ? firstRowStart : row === 1 ? secondRowStart : thirdRowStart;
            while (j < walking && cells[j] < firstCell) j++;
            if (row === 0) firstRowStart = j;
            else if (row === 1) secondRowStart = j;
            else thirdRowStart = j;
            for (; j < walking && cells[j] <= lastCell; j++) {
                const dx = x - gridPositions[j * 3];
                const dy = y - gridPositions[j * 3 + 1];
                const dz = z - gridPositions[j * 3 + 2];
                const distanceSqr = dx * dx + dy * dy + dz * dz;
                // Which agents in the cells are in range is hard to predict. So every one is written, and only the ones that
                // are in range stay: the next one goes to the same place otherwise. There is space for all agents.
                nearby[found] = slots[j];
                distances[found] = distanceSqr;
                // Skip agents above or below, for example on another floor.
                const isApart = Math.abs(dy) >= (ownHeight + gridHeights[j]) / 2;
                found += 1 - (+(distanceSqr >= rangeSqr) | +(j === i) | +isApart);
            }
        }
        ranges[slot * 2 + 1] = found;
    }
});

/** Collects the walls around agents that moved away from where that was done before. */
export const updateWalls = system((world) => {
    reserveMemory(world);
    world
        .query(Walking, R(Motion), R(Agent), Walls, R(Corridor), R(PathFilter))
        .each((motion, { collisionQueryRange: range }, walls, { path }, filter) => {
            const { center, polys } = walls;
            const dx = center.$0 - motion.position.$0;
            const dy = center.$1 - motion.position.$1;
            const dz = center.$2 - motion.position.$2;
            const isNear = !(Math.sqrt(dx * dx + dy * dy + dz * dz) > range * 0.25);
            if (isNear && walls.polyCount > 0 && areValid(world, polys.array, polys.offset, walls.polyCount, filter)) return;

            motion.position.read(position);
            center.write(position);
            walls.count = 0;
            walls.polyCount = 0;
            if (!findLocalNeighbourhood(nearby, world, firstOf(path), position, range, filter)) return;
            const polyCount = Math.min(nearby.length, MAX_WALL_POLYS);
            for (let i = 0; i < polyCount; i++) polys.set(i, nearby.refs[i]);
            walls.polyCount = polyCount;
            const count = findNearestWalls(world, nearby, found, position, polyCount, range, filter);
            const { segments } = walls;
            for (let i = 0; i < count; i++) {
                for (let j = 0; j < 6; j++) segments.set(i * 6 + j, found.positions[nearestWalls[i] * 6 + j]);
            }
            walls.count = count;
        });
});

/** Finds the next corners on the path of every agent, and takes shortcuts. */
export const updateCorners = system((world) => {
    world.query(Corners).each((next) => {
        next.count = 0;
    });
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(PathOptions), R(Corridor), R(PathFilter), Corners)
        .each(({ radius }, options, corridor, filter, next) => {
            const { path } = corridor;
            corridor.position.read(position);
            corridor.target.read(target);
            const first = findCorners(world, nextCorners, path, position, target, MAX_CORNERS);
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
            takeShortcut(world, path, position, target, range, filter);
        });
});

/** Seconds to cross an off-mesh connection. */
const CROSSING_DURATION = 0.5;

const end = vec3.create();

/** Starts to cross an off-mesh connection when an agent reaches it. */
export const enterOffMeshConnections = system((world) => {
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(Corners), R(Motion), Corridor, Self)
        .each(({ radius }, { count, positions, refs, flags }, motion, corridor, agent) => {
            if (count === 0 || (flags.at(count - 1) & POINT_OFF_MESH) === 0) return;
            const dx = positions.at(count * 3 - 3) - motion.position.$0;
            const dz = positions.at(count * 3 - 1) - motion.position.$2;
            if (dx * dx + dz * dz >= radius * 2.25 * (radius * 2.25)) return;
            const connection = refs.at(count - 1);
            if (connection === NO_REF || !moveOverOffMeshConnection(end, world, corridor.path, connection)) return;
            corridor.position.write(end);
            // The state is added after the walk, when `end` is another agent's.
            Locomotion.enter(agent, Crossing({ start: motion.position.read(vec3.create()), end: vec3.clone(end), connection }));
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

/**
 * Makes the velocity that every agent wants the one it gets, which avoiding an obstacle can still change. The bodies get a copy,
 * for agents that avoid each other.
 */
export const shareVelocities = system((world) => {
    if (world.query(Slot).length === 0) return;
    const { desiredVelocity: shared } = world.get(Bodies)!.columns;
    world.query(R(Slot), Motion).each(({ index: slot }, { desiredVelocity, newVelocity }) => {
        shared[slot * 3] = newVelocity.$0 = desiredVelocity.$0;
        shared[slot * 3 + 1] = newVelocity.$1 = desiredVelocity.$1;
        shared[slot * 3 + 2] = newVelocity.$2 = desiredVelocity.$2;
    });
});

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

const COLLISION_ITERATIONS = 4;
const COLLISION_RESOLVE_FACTOR = 0.7;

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
    } = world.get(Bodies)!.columns;
    world.query(R(Slot), R(Motion), Self).each(({ index: slot }, { position }, agent) => {
        positions[slot * 3] = position.$0;
        positions[slot * 3 + 1] = position.$1;
        positions[slot * 3 + 2] = position.$2;
        isWalking[slot] = +agent.has(Walking);
    });
    const { body: neighbours } = world.get(NearbyBodies)!.columns;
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

const start = vec3.create();
const goal = vec3.create();

/** Moves agents back onto the nav mesh. */
export const updateCorridors = system((world) => {
    if (world.query(Slot).length === 0) return;
    const { position: positions } = world.get(Bodies)!.columns;
    world.query(Walking, R(Slot), Corridor, R(PathFilter), Motion).each(({ index: slot }, { position, path }, filter, motion) => {
        vec3.fromBuffer(goal, positions, slot * 3);
        position.read(start);
        movePosition(world, path, start, goal, filter);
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
