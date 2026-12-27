import { type Vec3, vec3 } from 'math';
import { describe, expect, test } from 'vitest';
import { crowd, generateSoloNavMesh, type SoloNavMeshOptions } from '../blocks';
import {
    addOffMeshConnection,
    createFindNearestPolyResult,
    DEFAULT_QUERY_FILTER,
    findNearestPoly,
    type NavMesh,
    OffMeshConnectionDirection,
} from '../src';

const options: SoloNavMeshOptions = {
    cellSize: 0.2,
    cellHeight: 0.1,
    walkableRadiusVoxels: 1,
    walkableRadiusWorld: 0.2,
    walkableClimbVoxels: 4,
    walkableClimbWorld: 0.4,
    walkableHeightVoxels: 10,
    walkableHeightWorld: 1,
    walkableSlopeAngleDegrees: 45,
    borderSize: 0,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 1.2,
    detailSampleMaxError: 0.1,
};

/** a nav mesh of flat rectangles: [min x, min z, max x, max z, y] */
const createFloors = (floors: [number, number, number, number, number?][]): NavMesh => {
    const positions: number[] = [];
    const indices: number[] = [];
    for (const [x0, z0, x1, z1, y = 0] of floors) {
        const base = positions.length / 3;
        positions.push(x0, y, z0, x1, y, z0, x1, y, z1, x0, y, z1);
        indices.push(base, base + 2, base + 1, base, base + 3, base + 2);
    }
    return generateSoloNavMesh({ positions, indices }, options).navMesh;
};

/** a zigzag of corridors, so that finding a path through it takes many iterations */
const createZigzag = (): NavMesh => {
    const floors: [number, number, number, number][] = [];
    for (let i = 0; i < 20; i++) {
        floors.push([i * 3, 0, i * 3 + 2, 20]);
        floors.push(i % 2 === 0 ? [i * 3 + 2, 18, i * 3 + 3, 20] : [i * 3 + 2, 0, i * 3 + 3, 2]);
    }
    return createFloors(floors);
};

const agentParams: crowd.AgentParams = {
    radius: 0.3,
    height: 1,
    maxAcceleration: 20,
    maxSpeed: 4,
    collisionQueryRange: 5,
    separationWeight: 1,
    updateFlags: 0,
    queryFilter: DEFAULT_QUERY_FILTER,
};

const moveTo = (c: crowd.Crowd, navMesh: NavMesh, agentId: string, position: Vec3) => {
    const target = findNearestPoly(createFindNearestPolyResult(), navMesh, position, [1, 1, 1], DEFAULT_QUERY_FILTER);
    expect(target.success).toBe(true);
    crowd.requestMoveTarget(c, agentId, target.nodeRef, target.position);
};

const update = (c: crowd.Crowd, navMesh: NavMesh, updates: number, deltaTime = 1 / 60) => {
    for (let i = 0; i < updates; i++) crowd.update(c, navMesh, deltaTime);
};

describe('crowd', () => {
    test('an agent stops after resetMoveTarget', () => {
        const navMesh = createFloors([[-20, -5, 20, 5]]);
        const c = crowd.create(0.3);
        const id = crowd.addAgent(c, navMesh, [-10, 0, 0], agentParams);
        moveTo(c, navMesh, id, [10, 0, 0]);
        update(c, navMesh, 60);

        crowd.resetMoveTarget(c, id);
        const before = c.agents[id].position[0];
        update(c, navMesh, 240);

        expect(c.agents[id].position[0] - before).toBeLessThan(1);
        expect(vec3.length(c.agents[id].velocity)).toBe(0);
    });

    test('isAgentAtTarget stays true after the agent arrived', () => {
        const navMesh = createFloors([[0, 0, 10, 10]]);
        const c = crowd.create(1);
        const agentId = crowd.addAgent(c, navMesh, [1, 0, 1], agentParams);
        moveTo(c, navMesh, agentId, [8, 0, 8]);
        let arrival = -1;
        for (let update = 0; update < 600; update++) {
            crowd.update(c, navMesh, 1 / 60);
            const isAtTarget = crowd.isAgentAtTarget(c, agentId, 0.3);
            if (isAtTarget && arrival === -1) arrival = update;
            if (arrival !== -1) expect({ update, isAtTarget }).toEqual({ update, isAtTarget: true });
        }
        expect(arrival).toBeGreaterThan(0);
    });

    test('agents do not share the position array given to addAgent', () => {
        const navMesh = createFloors([[-20, -5, 20, 5]]);
        const c = crowd.create(0.3);
        const spawn: Vec3 = [0, 0, 0];
        const a = crowd.addAgent(c, navMesh, spawn, agentParams);
        const b = crowd.addAgent(c, navMesh, spawn, agentParams);
        moveTo(c, navMesh, a, [5, 0, 0]);
        moveTo(c, navMesh, b, [-5, 0, 0]);
        update(c, navMesh, 300);

        expect(spawn).toEqual([0, 0, 0]);
        expect(c.agents[a].position[0]).toBeCloseTo(5, 0);
        expect(c.agents[b].position[0]).toBeCloseTo(-5, 0);
    });

    test('an agent follows the partial path while the full path is being computed', () => {
        const navMesh = createZigzag();
        const c = crowd.create(0.3);
        c.quickSearchIterations = 4;
        c.maxIterationsPerUpdate = 1;
        const id = crowd.addAgent(c, navMesh, [1, 0, 2], agentParams);
        moveTo(c, navMesh, id, [55, 0, 10]);
        update(c, navMesh, 60);

        expect(c.agents[id].targetState).toBe(crowd.AgentTargetState.WAITING_FOR_PATH);
        expect(c.agents[id].position[2]).toBeGreaterThan(4);

        // and it still gets to the target
        update(c, navMesh, 6000);
        expect(vec3.distance(c.agents[id].position, [55, 0.1, 10])).toBeLessThan(0.5);
    });

    test('an agent does not keep walking to its old target while the path to a new one is being computed', () => {
        const navMesh = createZigzag();
        const c = crowd.create(0.3);
        const id = crowd.addAgent(c, navMesh, [1, 0, 10], agentParams);
        moveTo(c, navMesh, id, [1, 0, 1]);
        update(c, navMesh, 20);

        // the way to the new target is in the opposite direction
        c.quickSearchIterations = 4;
        c.maxIterationsPerUpdate = 1;
        moveTo(c, navMesh, id, [55, 0, 10]);
        const before = c.agents[id].position[2];
        update(c, navMesh, 60);

        expect(c.agents[id].targetState).toBe(crowd.AgentTargetState.WAITING_FOR_PATH);
        expect(c.agents[id].position[2]).toBeGreaterThan(before);
    });

    test('agents on different floors do not push each other', () => {
        const navMesh = createFloors([
            [-10, -10, 10, 10, 0],
            [-10, -10, 10, 10, 3],
        ]);
        const c = crowd.create(0.3);
        const below = crowd.addAgent(c, navMesh, [0, 0, 0], agentParams);
        const above = crowd.addAgent(c, navMesh, [0.2, 3, 0], agentParams);
        const beside = crowd.addAgent(c, navMesh, [2, 0, 0], agentParams);
        update(c, navMesh, 1);

        expect(c.agents[below].position[0]).toBeCloseTo(0, 6);
        expect(c.agents[above].position[0]).toBeCloseTo(0.2, 6);
        expect(c.agents[below].neis.map((n) => n.agentId)).toEqual([beside]);
        expect(c.agents[above].neis).toEqual([]);
    });

    test('obstacle avoidance considers the nearest agents when there are more than it has space for', () => {
        const navMesh = createFloors([[-20, -20, 20, 20]]);

        const plan = (others: number): Vec3 => {
            const c = crowd.create(0.3);
            for (let i = 0; i < others; i++) {
                const position: Vec3 = [-2.4 + (i % 8) * 0.05, 0, -1.6 + Math.floor(i / 8) * 0.05];
                crowd.addAgent(c, navMesh, position, { ...agentParams, radius: 0.01 });
            }
            const id = crowd.addAgent(c, navMesh, [0, 0, 0], {
                ...agentParams,
                updateFlags: crowd.CrowdUpdateFlags.OBSTACLE_AVOIDANCE,
            });
            // right in the way
            crowd.addAgent(c, navMesh, [1.5, 0, 0], agentParams);
            crowd.requestMoveVelocity(c, id, [4, 0, 0]);
            update(c, navMesh, 1);
            expect(c.agents[id].neis.length).toBe(others + 1);
            return c.agents[id].newVelocity;
        };

        // going straight ahead is [4, 0, 0]
        expect(Math.abs(plan(0)[2])).toBeGreaterThan(0.5);
        expect(Math.abs(plan(40)[2])).toBeGreaterThan(0.5);
    });

    test.each([1 / 60, 0.1, 0.25, 0.5])('an agent lands on the end of an off-mesh connection, %f s per update', (deltaTime) => {
        const navMesh = createFloors([
            [-10, -10, -1, 10],
            [1, -10, 10, 10],
        ]);
        addOffMeshConnection(navMesh, {
            start: [-2, 0, 0],
            end: [8, 0, 0],
            radius: 0.5,
            direction: OffMeshConnectionDirection.BIDIRECTIONAL,
            flags: 1,
            area: 1,
        });
        const c = crowd.create(0.3);
        const id = crowd.addAgent(c, navMesh, [-3, 0, 0], agentParams);
        moveTo(c, navMesh, id, [9, 0, 0]);

        const agent = c.agents[id];
        for (let i = 0; i < 200 && agent.state !== crowd.AgentState.OFFMESH; i++) {
            update(c, navMesh, 1);
            if (agent.position[0] > 0) break;
        }
        for (let i = 0; i < 100 && agent.state === crowd.AgentState.OFFMESH; i++) {
            update(c, navMesh, 1, deltaTime);
        }

        expect(agent.position).toEqual([8, 0, 0]);
        expect(agent.velocity).toEqual([0, 0, 0]);
    });

    test('an agent approaches an unreachable target when an off-mesh connection is the closest node to it', () => {
        // the target is on an island next to the start of a connection that leads somewhere else
        const navMesh = createFloors([
            [-10, -10, -1, 10],
            [4, -10, 14, 10],
            [-0.4, -2, 2.6, 2],
        ]);
        addOffMeshConnection(navMesh, {
            start: [-1.6, 0, 0],
            end: [13, 0, 0],
            radius: 0.5,
            direction: OffMeshConnectionDirection.BIDIRECTIONAL,
            flags: 1,
            area: 1,
        });
        const c = crowd.create(0.3);
        const id = crowd.addAgent(c, navMesh, [-8, 0, 5], agentParams);
        moveTo(c, navMesh, id, [0.2, 0, 0]);
        update(c, navMesh, 600);

        const agent = c.agents[id];
        expect(agent.targetState).toBe(crowd.AgentTargetState.VALID);
        expect(agent.targetPathIsPartial).toBe(true);
        expect(agent.position[0]).toBeCloseTo(-1.2, 0);
        expect(agent.position[2]).toBeCloseTo(0, 0);
    });
});
