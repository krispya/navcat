import { f64, i32, trait } from 'koota';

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
