import { f64, i32, machine, trait, u8 } from 'koota';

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
