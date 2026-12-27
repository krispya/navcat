import { createActions, type Entity, system } from 'koota';
import { type Vec3, vec3 } from 'math';
import { NO_REF } from '../nav-mesh/nodes';
import { createNearestPoly, findNearestPoly } from '../query/closest';
import { DEFAULT_FILTER, type QueryFilter } from '../query/filter';
import { createWallSegments } from '../query/neighbourhood';
import { createNodePath } from '../query/node-path';
import { createRaycastResult } from '../query/raycast';
import { takeSlicedSearch } from '../query/sliced-search';
import { POINT_END } from '../query/straight-path';
import { createSurfaceMove } from '../query/surface';
import { createRefList } from '../shared/lists';
import { reserveRows } from '../shared/tables';
import { reserveAvoidance } from './avoidance';
import { assignSlots, findNeighbours } from './bodies';
import { resetPath } from './corridor';
import { crossOffMeshConnections, integrate, resolveCollisions, updateCorridors } from './movement';
import { checkPaths, findPaths, optimizeTopology, releasePathSearches } from './planning';
import {
    avoidObstacles,
    enterOffMeshConnections,
    separate,
    shareVelocities,
    steer,
    updateCorners,
    updateWalls,
} from './steering';
import {
    Agent,
    AgentOrder,
    Body,
    Corners,
    Corridor,
    Crossing,
    Crowd,
    CrowdScratch,
    Following,
    GridBody,
    Idle,
    Locomotion,
    Motion,
    Navigation,
    NearbyBody,
    OffNavMesh,
    PathFilter,
    Requested,
    Slot,
    Steered,
    Target,
    Walking,
    Walls,
} from './traits';

const nearest = createNearestPoly();

/** What to do with the agents of a world. */
export const crowdActions = createActions((world) => ({
    /**
     * Prepares a world that has a nav mesh for agents. They are placed on the nav mesh if they are at most `maxAgentRadius` away
     * from it.
     */
    createCrowd(options: { maxAgentRadius?: number } = {}) {
        world.upsert(Crowd, options);
        if (world.has(CrowdScratch)) return;
        world.add(
            CrowdScratch({
                search: takeSlicedSearch(world),
                path: createNodePath(),
                merged: createRefList(),
                move: createSurfaceMove(),
                ray: createRaycastResult(),
                nearby: createRefList(),
                walls: createWallSegments(),
            }),
        );
        // Every table needs a row to have columns.
        for (const trait of [Body, GridBody, NearbyBody]) reserveRows(world, 1, trait);
        reserveAvoidance(world);
        releasePathSearches(world);
    },

    /**
     * Adds an agent. When there is no nav mesh at its position, its state is `OffNavMesh`. Give it `Separation` and
     * `ObstacleAvoidance` to keep a distance from other agents, and to steer around them.
     */
    addAgent(position: Vec3, params: Parameters<typeof Agent>[0] = {}, filter: QueryFilter = DEFAULT_FILTER): Entity {
        const { maxAgentRadius, nextOrder } = world.get(Crowd)!;
        world.set(Crowd, { nextOrder: nextOrder + 1 });
        const halfExtents = vec3.fromValues(maxAgentRadius, maxAgentRadius, maxAgentRadius);
        const isValid = findNearestPoly(nearest, world, position, halfExtents, filter);
        const start = isValid ? nearest.position : position;
        const path = createRefList();
        resetPath(path, isValid ? nearest.ref : NO_REF);
        return world.spawn(
            Agent(params),
            AgentOrder({ order: nextOrder }),
            Slot,
            Motion({ position: start }),
            Target,
            Corridor({ position: start, target: start, path }),
            Corners,
            Walls,
            PathFilter(filter),
            isValid ? Walking : OffNavMesh,
            Navigation,
        );
    },

    /** Sends an agent to a position on the nav mesh. */
    requestMoveTarget(agent: Entity, ref: number, position: Vec3) {
        agent.set(Target, { ref, position, isPartial: false, pathTime: 0 });
        Navigation.enter(agent, Requested);
    },

    /** Moves an agent with a velocity, without a target. */
    requestMoveVelocity(agent: Entity, velocity: Vec3) {
        agent.set(Target, { ref: NO_REF });
        Navigation.enter(agent, Steered({ velocity }));
    },

    /** Stops an agent. */
    resetMoveTarget(agent: Entity) {
        agent.set(Target, { ref: NO_REF, isPartial: false });
        agent.set(Motion, { desiredVelocity: [0, 0, 0] });
        Navigation.enter(agent, Idle);
    },

    /**
     * Puts an agent on the other side of the off-mesh connection it is crossing. For agents without
     * `autoTraverseOffMeshConnections`. Returns whether it was crossing one.
     */
    completeOffMeshConnection(agent: Entity): boolean {
        const crossing = agent.get(Crossing);
        if (!crossing) return false;
        agent.set(Motion, { position: crossing.end as Vec3, velocity: [0, 0, 0], desiredVelocity: [0, 0, 0] });
        Locomotion.enter(agent, Walking);
        return true;
    },
}));

/** Whether the agent is within `threshold` of the end of its path. */
export function isAgentAtTarget(agent: Entity, threshold: number): boolean {
    if (!agent.has(Following)) return false;
    const { count, positions, flags } = agent.get(Corners)!;
    let end = agent.get(Corridor)!.target as Vec3;
    if (count > 0) {
        if ((flags[count - 1] & POINT_END) === 0) return false;
        end = vec3.fromBuffer(vec3.create(), positions, count * 3 - 3);
    } else if (!agent.has(Walking)) {
        return false;
    }
    // A walking agent without corners is right at the end of its path: corners that are too close are left out.
    return vec3.distance(agent.get(Motion)!.position as Vec3, end) <= threshold;
}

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
