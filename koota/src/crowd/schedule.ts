import { system } from 'koota';
import { avoidObstacles, shareVelocities } from './systems/avoidance';
import { assignSlots, findNeighbours } from './systems/bodies';
import { crossOffMeshConnections, enterOffMeshConnections } from './systems/crossing';
import { integrate, resolveCollisions, updateCorridors } from './systems/movement';
import { checkPaths, findPaths, optimizeTopology } from './systems/planning';
import { separate, steer, updateCorners } from './systems/steering';
import { updateWalls } from './systems/walls';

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
