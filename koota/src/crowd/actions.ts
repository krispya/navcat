import { createActions, type Entity } from 'koota';
import { type Vec3, vec3 } from 'math';
import { createNearestPoly, findNearestPoly } from '../nav-mesh/closest';
import { DEFAULT_FILTER, type QueryFilter } from '../nav-mesh/filter';
import { NO_REF } from '../nav-mesh/nodes';
import { PathFilter } from '../query/traits';
import { createRefList } from '../shared/lists';
import { resetPath } from './corridor';
import {
    Agent,
    AgentOrder,
    Corners,
    Corridor,
    Crossing,
    Crowd,
    Idle,
    Locomotion,
    Motion,
    Navigation,
    OffNavMesh,
    PathOptions,
    Requested,
    Slot,
    Steered,
    Target,
    Walking,
    Walls,
} from './traits';

const nearest = createNearestPoly();

/** The size of an agent, how it moves and how it follows its path. */
export type AgentParams = Parameters<typeof Agent>[0] & Parameters<typeof PathOptions>[0];

/** What to do with the agents of a world. */
export const crowdActions = createActions((world) => ({
    /**
     * Adds an agent where the nav mesh is nearest to a position, at most `Crowd.maxAgentRadius` away. When there is none, its state is
     * `OffNavMesh`. Give it `Separation` and `ObstacleAvoidance` to keep a distance from other agents, and to steer around them.
     */
    addAgent(position: Vec3, params: AgentParams = {}, filter: QueryFilter = DEFAULT_FILTER): Entity {
        const { maxAgentRadius, nextOrder } = world.get(Crowd)!;
        world.set(Crowd, { nextOrder: nextOrder + 1 });
        const halfExtents = vec3.fromValues(maxAgentRadius, maxAgentRadius, maxAgentRadius);
        const isValid = findNearestPoly(nearest, world, position, halfExtents, filter);
        const start = isValid ? nearest.position : position;
        const path = createRefList();
        resetPath(path, isValid ? nearest.ref : NO_REF);
        return world.spawn(
            Agent(params),
            PathOptions(params),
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
        agent.set(Motion, { desiredVelocity: vec3.create() });
        Navigation.enter(agent, Idle);
    },

    /**
     * Puts an agent on the other side of the off-mesh connection it is crossing. For agents without
     * `autoTraverseOffMeshConnections`. Returns whether it was crossing one.
     */
    completeOffMeshConnection(agent: Entity): boolean {
        const crossing = agent.get(Crossing);
        if (!crossing) return false;
        agent.set(Motion, { position: crossing.end, velocity: vec3.create(), desiredVelocity: vec3.create() });
        Locomotion.enter(agent, Walking);
        return true;
    },
}));
