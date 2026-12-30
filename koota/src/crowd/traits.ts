// The Koota optimizer reads traits from files that import only packages, types, and files that import only packages themselves.

import { type Entity, f64, i32, machine, trait, u8 } from 'koota';
import { createFilter } from '../nav-mesh/filter';
import type { WallSegments } from '../query/neighbourhood';
import type { NodePath } from '../query/node-path';
import type { RaycastResult } from '../query/raycast';
import type { StraightPath } from '../query/straight-path';
import type { SurfaceMove } from '../query/surface';
import { createRefList, type RefList } from '../shared/lists';

// --- world traits ---

/** How the agents of a world look for paths. Change this with `world.set(Crowd, ...)`. */
export const Crowd = trait({
    /** Agents and targets are placed on the nav mesh if they are at most this far away from it. */
    maxAgentRadius: 0.6,
    /** how many nodes all path searches together can visit in an update */
    maxIterationsPerUpdate: 600,
    /** how many nodes the path search of an agent can visit in an update */
    maxIterationsPerAgent: 200,
    /**
     * How many nodes to visit right after a target was set. Long paths take several updates, but agents already start
     * moving with what was found.
     */
    quickSearchIterations: 20,
    /** the `order` of the next agent */
    nextOrder: 0,
});

/** What the systems need for a moment, in memory that is reused from one agent to the next. */
export type CrowdScratch = {
    /** for paths that are looked for right away, see `takeQuickSearch` */
    search: Entity | null;
    path: NodePath;
    merged: RefList;
    move: SurfaceMove;
    ray: RaycastResult;
    /** the next corners on the path of an agent */
    corners: StraightPath;
    /** the polygons around an agent, and their walls */
    nearby: RefList;
    walls: WallSegments;
    /** the nearest of those walls, as indices, and their squared distances */
    nearestWalls: Int32Array;
    wallDistances: Float64Array;
};

export const CrowdScratch = trait((): CrowdScratch => {
    throw new Error('use createWorld or prepareWorld of navcat');
});

// --- an agent and its body ---

/** The size of an agent and how it moves. Distances and speeds are in world units and seconds. */
export const Agent = trait({
    radius: f64(0.3),
    height: f64(1.8),
    maxAcceleration: f64(8),
    maxSpeed: f64(3.5),
    /** how far away other agents and walls matter */
    collisionQueryRange: f64(3),
});

export const Motion = trait({
    position: f64([0, 0, 0]),
    velocity: f64([0, 0, 0]),
    /** the velocity for following the path, before avoiding obstacles */
    desiredVelocity: f64([0, 0, 0]),
    /** the velocity after avoiding obstacles */
    newVelocity: f64([0, 0, 0]),
});

/** When an agent was added. This increases with every agent. */
export const AgentOrder = trait({ order: f64(0) });

/** On the nav mesh. */
export const Walking = trait();

/** Crossing an off-mesh connection. */
export const Crossing = trait({
    /** seconds since the start */
    time: 0,
    start: [0, 0, 0],
    end: [0, 0, 0],
    connection: i32(-1),
});

/** There is no nav mesh where the agent is, and it can't move any more. */
export const OffNavMesh = trait();

/** How an agent moves. */
export const Locomotion = machine({
    states: { Walking, Crossing, OffNavMesh },
    initial: Walking,
    transitions: {
        Walking: [Crossing, OffNavMesh],
        Crossing: [Walking],
        OffNavMesh: [],
    },
});

/** The place of an agent when they are sorted by `AgentOrder`, which is the row of its `Bodies` in this update. */
export const Slot = trait({ index: i32(0) });

/**
 * What agents need to know about each other, in one place, so that it doesn't matter which table an agent is in. The body of an agent is
 * in the row `Slot.index`.
 */
export const Bodies = trait([
    {
        position: f64([0, 0, 0]),
        velocity: f64([0, 0, 0]),
        desiredVelocity: f64([0, 0, 0]),
        radius: f64(0),
        height: f64(0),
        queryRange: f64(0),
        /** whether others can push it away */
        isWalking: u8(0),
        /** the first `NearbyBodies`, and the end */
        nearby: i32([0, 0]),
        /** how far it is pushed along x and z */
        displacement: f64([0, 0]),
    },
]);

/** A body that is near another one. */
export const NearbyBodies = trait([
    {
        body: i32(0),
        distanceSqr: f64(0),
    },
]);

/** A body in the grid that finds the ones near each other. They are sorted by cell. */
export const GridBodies = trait([
    {
        cell: f64(0),
        body: i32(0),
        position: f64([0, 0, 0]),
        height: f64(0),
    },
]);

// --- where an agent goes ---

/** How an agent follows its path. */
export const PathOptions = trait({
    /** how far to look for shortcuts, or 0 for 30 times the radius */
    pathOptimizationRange: f64(0),
    /** start turning before reaching a corner */
    anticipateTurns: true,
    /** take shortcuts to corners that can be seen */
    optimizeVisibility: true,
    /** look for shorter paths nearby from time to time */
    optimizeTopology: true,
    /**
     * Cross off-mesh connections in a straight line. Otherwise the agent stays in the state `Crossing` until
     * `completeOffMeshConnection`.
     */
    autoTraverseOffMeshConnections: true,
});

/** Where an agent can go. */
export const PathFilter = trait(createFilter);

/** Where an agent wants to go. How it gets there is in `Navigation`. */
export const Target = trait({
    ref: i32(-1),
    position: f64([0, 0, 0]),
    /** The target can't be reached. The agent goes as near as possible. */
    isPartial: false,
    /** seconds since the path was requested or found */
    pathTime: f64(0),
    /** seconds since the last attempt to find a shorter path */
    optimizeTime: f64(0),
});

/**
 * The polygons between an agent and its target.
 *
 * The corridor follows the agent when that doesn't move exactly along its path, so it rarely has to be searched again.
 */
export const Corridor = trait({
    position: f64([0, 0, 0]),
    target: f64([0, 0, 0]),
    /** the nodes from the position to the target */
    path: createRefList,
});

export const MAX_CORNERS = 3;

/** The next corners on the path. */
export const Corners = trait({
    count: i32(0),
    positions: f64([0, 0, 0, 0, 0, 0, 0, 0, 0]),
    refs: i32([0, 0, 0]),
    /** `POINT_OFF_MESH` and `POINT_END` */
    flags: i32([0, 0, 0]),
});

export const MAX_WALLS = 8;
export const MAX_WALL_POLYS = 16;

/** The nearest walls around an agent, nearest first. */
export const Walls = trait({
    /** where the agent was when the walls were collected */
    center: f64([0, 0, 0]),
    count: i32(0),
    /** the start and end of every wall */
    segments: f64([
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0,
    ]),
    /** the polygons whose walls were considered */
    polyCount: i32(0),
    polys: i32([0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
});

// --- what an agent is doing ---

/** Nowhere to go. */
export const Idle = trait();

/** Moves with a given velocity. */
export const Steered = trait({ velocity: [0, 0, 0] });

/** Has a new target. The next update looks for a path. */
export const Requested = trait({
    /** the target didn't change, only the path to it */
    isReplan: false,
});

/** Follows the start of the path while the rest is being computed. */
export const Waiting = trait({
    /** where the path so far ends */
    startRef: i32(-1),
    start: [0, 0, 0],
    isReplan: false,
    /** The path search. Many agents can be waiting for a path, but only a few of them are searching. */
    search: (): Entity | null => null,
});

/** Follows its path. */
export const Following = trait();

/** There is no path. */
export const Lost = trait();

/** What an agent does to get to its `Target`. */
export const Navigation = machine({
    states: { Idle, Steered, Requested, Waiting, Following, Lost },
    initial: Idle,
    transitions: {
        Idle: [Idle, Steered, Requested],
        Steered: [Idle, Steered, Requested],
        Requested: [Idle, Steered, Requested, Waiting, Following, Lost],
        Waiting: [Idle, Steered, Requested, Following, Lost],
        Following: [Idle, Steered, Requested],
        Lost: [Idle, Steered, Requested],
    },
});
