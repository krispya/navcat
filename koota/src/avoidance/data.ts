import { MAX_WALLS } from '../crowd/traits';
import { createRows, f64, resize, u8 } from '../shared/rows';

/** How many bodies can be avoided at a time. */
export const MAX_AVOIDED = 32;

/** Makes the memory to look for the velocity of one agent at a time. Nothing of it outlives an update but the turns. */
export function createAvoidance() {
    const avoidance = {
        /** The agent that looks for a velocity. */
        avoider: {
            position: [0, 0, 0],
            velocity: [0, 0, 0],
            desiredVelocity: [0, 0, 0],
            radius: 0,
            /** how many `bodies` and `walls` there are */
            bodyCount: 0,
            wallCount: 0,
            /** The turns between two samples on a ring, which are the same for most agents: the cosine and sine, and those of half of it. */
            divisions: 0,
            turn: [0, 0],
            halfTurn: [0, 0],
        },
        /** A body that the avoider steers around. All of this is on the xz plane. */
        bodies: createRows({
            velocity: [f64, 2],
            /** the way to its center */
            offset: [f64, 2],
            /** the squared distance between the outlines, or less than 0 when they overlap */
            gap: f64,
            /** the direction to its center */
            direction: [f64, 2],
            /** the side to pass on */
            side: [f64, 2],
        }),
        /** A wall that the avoider steers around. */
        walls: createRows({
            direction: [f64, 2],
            /** the way from its start to the agent */
            offset: [f64, 2],
            /** the cross product of those */
            cross: f64,
            isTouching: u8,
        }),
        /** A velocity to try. */
        samples: createRows({
            velocity: [f64, 2],
            /** where it is around the center, for samples on rings */
            offset: [f64, 2],
        }),
    };
    resize(avoidance.bodies, MAX_AVOIDED);
    resize(avoidance.walls, MAX_WALLS);
    return avoidance;
}

export type Avoidance = ReturnType<typeof createAvoidance>;
export type Avoider = Avoidance['avoider'];
export type AvoidedBodies = Avoidance['bodies']['columns'];
export type AvoidedWalls = Avoidance['walls']['columns'];
export type VelocitySamples = Avoidance['samples']['columns'];
