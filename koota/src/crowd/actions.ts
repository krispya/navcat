import { createActions, type Entity } from 'koota';
import { type Vec3, vec3 } from 'math';
import { createNearestPoly, findNearestPoly } from '../nav-mesh/closest';
import { DEFAULT_FILTER, type QueryFilter } from '../nav-mesh/filter';
import { NO_REF } from '../nav-mesh/nodes';
import { queryActions } from '../query/actions';
import { createWallSegments } from '../query/neighbourhood';
import { createNodePath } from '../query/node-path';
import { createRaycastResult } from '../query/raycast';
import { createStraightPath } from '../query/straight-path';
import { createSurfaceMove } from '../query/surface';
import { createRefList } from '../shared/lists';
import { reserveAvoidance } from './avoidance';
import { resetPath } from './corridor';
import { releasePathSearches } from './systems/planning';
import {
    Agent,
    AgentOrder,
    Bodies,
    Corners,
    Corridor,
    Crossing,
    Crowd,
    CrowdScratch,
    GridBodies,
    Idle,
    Locomotion,
    Motion,
    Navigation,
    NearbyBodies,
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
                search: queryActions(world).takeSlicedSearch(),
                path: createNodePath(),
                merged: createRefList(),
                move: createSurfaceMove(),
                ray: createRaycastResult(),
                corners: createStraightPath(),
                nearby: createRefList(),
                walls: createWallSegments(),
            }),
        );
        world.add(Bodies, GridBodies, NearbyBodies);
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
