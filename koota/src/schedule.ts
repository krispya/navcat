import { system } from 'koota';
import { assignSlots, findNeighbours, integrate, resolveCollisions } from './agents/systems';
import { avoidObstacles, separate, shareVelocities } from './avoidance/systems';
import {
    checkPaths,
    crossOffMeshConnections,
    enterOffMeshConnections,
    findPaths,
    optimizeTopology,
    steer,
    updateCorners,
    updateCorridors,
    updateWalls,
} from './crowd/systems';

/** Moves all agents. */
export const updateCrowd = system((world, dt: number) => {
    assignSlots(world);
    checkPaths(world, dt);
    optimizeTopology(world, dt);
    findPaths(world, dt);
    findNeighbours(world);
    updateWalls(world);
    updateCorners(world);
    enterOffMeshConnections(world);
    steer(world);
    separate(world);
    shareVelocities(world);
    avoidObstacles(world);
    integrate(world, dt);
    resolveCollisions(world);
    updateCorridors(world);
    crossOffMeshConnections(world, dt);
});
