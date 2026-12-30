import { f64, i32, trait, u8 } from 'koota';

/** Agents with this keep a distance from other agents. */
export const Separation = trait({ weight: f64(2) });

/**
 * Agents with this steer around other agents and walls. A velocity gets a penalty for each of these weights, and the one
 * with the lowest penalty is used.
 */
export const ObstacleAvoidance = trait({
    /** where to look for velocities, from 0 (any direction) to 1 (near the desired velocity) */
    velocityBias: f64(0.4),
    /** the penalty for being different from the desired velocity */
    desiredVelocityWeight: f64(2),
    /** the penalty for being different from the current velocity */
    currentVelocityWeight: f64(0.75),
    /** the penalty for passing on the wrong side */
    sideWeight: f64(0.75),
    /** the penalty for hitting something soon */
    impactTimeWeight: f64(2.5),
    /** how far to look ahead, in seconds */
    horizonTime: f64(2.5),
    /** the samples per ring, up to 32 */
    divisions: i32(7),
    /** up to 4 */
    rings: i32(2),
    /** how often to repeat the search around the best sample, each time half as wide */
    depth: i32(5),
});

/** The agent that looks for a velocity. There is one of these. */
export const Avoider = trait([
    {
        position: f64([0, 0, 0]),
        velocity: f64([0, 0, 0]),
        desiredVelocity: f64([0, 0, 0]),
        radius: f64(0),
        /** how many `AvoidedBodies` and `AvoidedWalls` there are */
        bodyCount: i32(0),
        wallCount: i32(0),
        /** The turns between two samples on a ring, which are the same for most agents: the cosine and sine, and those of half of it. */
        divisions: i32(0),
        turn: f64([0, 0]),
        halfTurn: f64([0, 0]),
    },
]);

/** A body that the `Avoider` steers around. All of this is on the xz plane. */
export const AvoidedBodies = trait([
    {
        velocity: f64([0, 0]),
        /** the way to its center */
        offset: f64([0, 0]),
        /** the squared distance between the outlines, or less than 0 when they overlap */
        gap: f64(0),
        /** the direction to its center */
        direction: f64([0, 0]),
        /** the side to pass on */
        side: f64([0, 0]),
    },
]);

/** A wall that the `Avoider` steers around. */
export const AvoidedWalls = trait([
    {
        direction: f64([0, 0]),
        /** the way from its start to the agent */
        offset: f64([0, 0]),
        /** the cross product of those */
        cross: f64(0),
        isTouching: u8(0),
    },
]);

/** A velocity to try. */
export const VelocitySamples = trait([
    {
        velocity: f64([0, 0]),
        /** where it is around the center, for samples on rings */
        offset: f64([0, 0]),
    },
]);
