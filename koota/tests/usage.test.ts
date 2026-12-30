// The example of the readme, using only what the package exports.

import { createWorld } from 'koota';
import { expect, test } from 'vitest';
import {
    createFilter,
    createNearestPoly,
    createPath,
    crowdActions,
    findNearestPoly,
    findPath,
    generateActions,
    isAgentAtTarget,
    Motion,
    ObstacleAvoidance,
    Separation,
    updateCrowd,
} from '../src';

// Two triangles, 10 by 10 m.
const positions = [0, 0, 0, 0, 0, 10, 10, 0, 10, 10, 0, 0];
const indices = [0, 1, 2, 0, 2, 3];
const options = {
    cellSize: 0.15,
    cellHeight: 0.15,
    walkableRadius: 0.3,
    walkableClimb: 0.5,
    walkableHeight: 1.8,
    walkableSlopeAngle: 45,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 0.9,
    detailSampleMaxError: 0.15,
};

test('finds a path and moves agents', () => {
    const world = createWorld();
    generateActions(world).generateSoloNavMesh(positions, indices, options);
    const filter = createFilter();

    // Results are written to an object that can be used again.
    const path = createPath();
    expect(findPath(path, world, [1, 0, 1], [9, 0, 9], [1, 1, 1], filter)).toBe(null);
    expect(path.points.length).toBe(2);

    const { createCrowd, addAgent, requestMoveTarget } = crowdActions(world);
    createCrowd();
    const agents = [addAgent([1, 0, 1], { maxSpeed: 3 }), addAgent([2, 0, 1], { maxSpeed: 3 })];
    for (const agent of agents) agent.add(Separation, ObstacleAvoidance);

    const target = createNearestPoly();
    expect(findNearestPoly(target, world, [9, 0, 9], [1, 1, 1], filter)).toBe(true);
    requestMoveTarget(agents[0], target.ref, target.position);
    for (let i = 0; i < 300; i++) updateCrowd(world, 1 / 60);

    expect(isAgentAtTarget(agents[0], 0.5)).toBe(true);
    const [x, , z] = agents[0].get(Motion)!.position;
    expect(Math.hypot(x - 9, z - 9)).toBeLessThan(0.5);
    world.destroy();
});
