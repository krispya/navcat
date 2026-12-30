// Simulates the crowds that rust/tests/parity/record.ts recorded.

import type { Entity, World } from 'koota';
import type { Vec3 } from 'math';
import { createRandom } from '../../rust/tests/parity/scenes';
import { Bodies, Crossing, Locomotion, Motion, NearbyBodies, OffNavMesh, Slot, Walking } from '../src/agents/traits';
import { AvoidedBodies, AvoidedWalls, Avoider, ObstacleAvoidance, Separation, VelocitySamples } from '../src/avoidance/traits';
import {
    avoidBody,
    avoidWall,
    reserveAvoidance,
    sampleAdaptive,
    sampleGrid,
    startAvoidance,
} from '../src/avoidance/velocity-search';
import { crowdActions } from '../src/crowd/actions';
import { isAgentAtTarget } from '../src/crowd/corridor';
import {
    Corners,
    Corridor,
    Crowd,
    Following,
    Idle,
    Lost,
    Navigation,
    Requested,
    Steered,
    Target,
    Waiting,
    Walls,
} from '../src/crowd/traits';
import { createNearestPoly } from '../src/nav-mesh/closest';
import { DEFAULT_FILTER } from '../src/nav-mesh/filter';
import { findRandomPoint, findRandomPointAroundCircle } from '../src/query/random';
import { updateCrowd } from '../src/schedule';
import { createWorld } from '../src/world';
import { nameOf, namesOf } from './names';
import type { Sections } from './parity';

type Random = () => number;

function spawnAgent(actions: ReturnType<typeof crowdActions>, position: Vec3, i: number, rand: Random): Entity {
    const params = {
        radius: 0.1 + rand() * 0.3,
        height: 0.5 + rand(),
        maxAcceleration: 4 + rand() * 16,
        maxSpeed: 1 + rand() * 4,
        collisionQueryRange: 1 + rand() * 3,
        pathOptimizationRange: i % 5 === 0 ? 3 : 0,
        anticipateTurns: (i & 1) !== 0,
        optimizeVisibility: (i & 8) !== 0,
        optimizeTopology: (i & 16) !== 0,
        autoTraverseOffMeshConnections: i % 7 !== 0,
    };
    const weight = rand() * 3;
    const agent = actions.addAgent(position, params);
    if ((i & 4) !== 0) agent.add(Separation({ weight }));
    if ((i & 2) !== 0) agent.add(ObstacleAvoidance({ divisions: 5 + (i % 4), rings: 1 + (i % 3) }));
    return agent;
}

/** The numbers that the other implementations have for the states. */
const AGENT_STATES = new Map<unknown, number>([
    [OffNavMesh, 0],
    [Walking, 1],
    [Crossing, 2],
]);
const TARGET_STATES = new Map<unknown, number>([
    [Idle, 0],
    [Lost, 1],
    [Following, 2],
    [Requested, 3],
    [Waiting, 5],
    [Steered, 6],
]);

/** Agents get random targets, velocities and resets. A third of them starts in a small area. */
export function runCrowd(
    out: Sections,
    world: World,
    seed: number,
    count: number,
    updates: number,
    onUpdate?: (update: number) => void,
) {
    const rand = createRandom(seed);
    const actions = crowdActions(world);
    // little enough that some agents have to wait
    world.set(Crowd, { maxIterationsPerUpdate: 100, maxIterationsPerAgent: 40, quickSearchIterations: 8 });
    const agents: Entity[] = [];
    const center = createNearestPoly();
    const point = createNearestPoly();
    findRandomPoint(center, world, DEFAULT_FILTER, rand);
    for (let i = 0; i < count; i++) {
        findRandomPoint(point, world, DEFAULT_FILTER, rand);
        if (i % 3 === 0) findRandomPointAroundCircle(point, world, center.ref, center.position, 1.5, DEFAULT_FILTER, rand);
        const position: Vec3 = i % 30 === 3 ? (agents[i - 3].get(Motion)!.position as Vec3) : [...point.position];
        if (i % 20 === 5) position[1] += 50;
        agents.push(spawnAgent(actions, position, i, rand));
    }
    for (let update = 0; update < updates; update++) {
        for (let i = 0; i < (update === 0 ? count : 2); i++) {
            const index = update === 0 ? i : Math.floor(rand() * agents.length);
            const agent = agents[index];
            const action = rand();
            findRandomPoint(point, world, DEFAULT_FILTER, rand);
            if (action < 0.8) actions.requestMoveTarget(agent, point.ref, point.position);
            else if (action < 0.9) actions.requestMoveVelocity(agent, [rand() * 4 - 2, 0, rand() * 4 - 2]);
            else if (action < 0.95) actions.resetMoveTarget(agent);
            else if (action < 0.98) actions.completeOffMeshConnection(agent);
            else {
                agent.destroy();
                agents.splice(index, 1);
                agents.push(spawnAgent(actions, point.position, update, rand));
            }
        }
        onUpdate?.(update);
        updateCrowd(world, update % 10 === 0 ? 0.1 : 1 / 30);

        const { nearby: ranges } = world.get(Bodies)!.columns;
        const { body: neighbours } = world.get(NearbyBodies)!.columns;
        const indices = new Map(agents.map((agent, i) => [agent.get(Slot)!.index, i]));
        for (const agent of agents) {
            const { position, velocity, desiredVelocity } = agent.get(Motion)!;
            const { index: slot } = agent.get(Slot)!;
            const target = agent.get(Target)!;
            out.add('motion', ...position, ...velocity, ...desiredVelocity);
            const isAtTarget = isAgentAtTarget(agent, 0.5);
            out.add(
                'states',
                AGENT_STATES.get(Locomotion.current(agent))!,
                TARGET_STATES.get(Navigation.current(agent))!,
                +target.isPartial,
                +isAtTarget,
                agent.get(Crossing)?.time ?? -1,
            );
            if (update % 5 > 0) continue;
            const corridor = agent.get(Corridor)!;
            out.add('paths', ...corridor.position, ...corridor.target, corridor.path.length, ...namesOf(world, corridor.path));
            const corners = agent.get(Corners)!;
            for (let i = 0; i < corners.count; i++) {
                const isOffMesh = (corners.flags[i] & 1) !== 0;
                out.add('paths', ...corners.positions.slice(i * 3, i * 3 + 3), nameOf(world, corners.refs[i]), +isOffMesh);
            }
            const first = ranges[slot * 2];
            const end = ranges[slot * 2 + 1];
            out.add('surroundings', end - first);
            for (let i = first; i < end; i++) out.add('surroundings', indices.get(neighbours[i])!);
            const walls = agent.get(Walls)!;
            out.add('surroundings', ...walls.segments.slice(0, walls.count * 6));
        }
    }
}

/** Identical agents in the same place, with the same target. */
export function runStackedCrowd(out: Sections, world: World) {
    const rand = createRandom(15);
    const actions = crowdActions(world);
    const start = createNearestPoly();
    const end = createNearestPoly();
    findRandomPoint(start, world, DEFAULT_FILTER, rand);
    findRandomPoint(end, world, DEFAULT_FILTER, rand);
    const agents: Entity[] = [];
    for (let i = 0; i < 4; i++) {
        agents.push(spawnAgent(actions, start.position, 0, createRandomFrom(rand, i === 0)));
        actions.requestMoveTarget(agents[i], end.ref, end.position);
    }
    for (let update = 0; update < 100; update++) {
        updateCrowd(world, 1 / 30);
        for (const agent of agents) {
            const { position, velocity } = agent.get(Motion)!;
            out.add('motion', ...position, ...velocity);
        }
    }
}

let repeated: number[] = [];

/** Returns the same numbers for every agent after the first one. */
function createRandomFrom(rand: Random, isFirst: boolean): Random {
    if (isFirst) repeated = Array.from({ length: 6 }, rand);
    let i = 0;
    return () => repeated[i++];
}

export function runObstacleAvoidance(out: Sections, seed: number, count: number) {
    const rand = createRandom(seed);
    const point = (size: number): Vec3 => [(rand() - 0.5) * size, (rand() - 0.5) * 0.2, (rand() - 0.5) * size];
    const velocity: Vec3 = [0, 0, 0];
    const world: World = createWorld();
    reserveAvoidance(world, 24);
    world.get(Bodies)!.resize(13);
    const all = world.get(Bodies)!.columns;
    const avoider = world.get(Avoider)!.columns;
    const bodies = world.get(AvoidedBodies)!.columns;
    const avoidedWalls = world.get(AvoidedWalls)!.columns;
    const samples = world.get(VelocitySamples)!.columns;
    for (let i = 0; i < count; i++) {
        const position = point(1);
        const write = (row: number, position: Vec3, radius: number, velocity: Vec3, desired: Vec3) => {
            all.position.set(position, row * 3);
            all.velocity.set(velocity, row * 3);
            all.desiredVelocity.set(desired, row * 3);
            all.radius[row] = radius;
        };
        // The agent has the first body.
        const bodyCount = i % 12;
        for (let j = 0; j < bodyCount; j++) write(j + 1, point(6), 0.1 + rand() * 0.4, point(4), point(4));
        const walls: [Vec3, Vec3][] = [];
        for (let j = 0; j < i % 5; j++) {
            const start = point(5);
            const end = point(5);
            // some touch the agent
            walls.push([j === 3 ? position : start, end]);
        }
        const weights = {
            velocityBias: rand() * 0.8,
            desiredVelocityWeight: rand() * 3,
            currentVelocityWeight: rand() * 2,
            sideWeight: rand() * 2,
            impactTimeWeight: rand() * 4,
            horizonTime: 0.5 + rand() * 3,
        };
        const radius = 0.1 + rand() * 0.4;
        const maxSpeed = i % 50 === 7 ? 0 : 1 + rand() * 4;
        const current = point(4);
        write(0, position, radius, current, i % 25 === 3 ? [0, 0, 0] : point(4));
        startAvoidance(all, avoider, 0);
        for (let j = 0; j < bodyCount; j++) avoidBody(all, avoider, bodies, j + 1);
        for (const [start, end] of walls) avoidWall(avoider, avoidedWalls, start[0], start[2], end[0], end[2]);
        out.add(
            'adaptive',
            ...sampleAdaptive(
                avoider,
                bodies,
                avoidedWalls,
                samples,
                velocity,
                maxSpeed,
                weights,
                1 + (i % 33),
                1 + (i % 4),
                1 + (i % 6),
            ),
        );
        out.add('grid', ...sampleGrid(avoider, bodies, avoidedWalls, samples, velocity, maxSpeed, weights, 5 + (i % 20)));
    }
    world.destroy();
}
