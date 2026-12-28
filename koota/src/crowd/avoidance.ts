import type { World } from 'koota';
import type { Vec3 } from 'math';
import { distanceToSegmentSqr } from '../shared/geometry';
import { overTables, reserve } from '../shared/tables';
import { AvoidedBodies, AvoidedWalls, Avoider, Bodies, MAX_WALLS, VelocitySamples } from './traits';

export type AvoidanceWeights = {
    velocityBias: number;
    desiredVelocityWeight: number;
    currentVelocityWeight: number;
    sideWeight: number;
    impactTimeWeight: number;
    horizonTime: number;
};

const MAX_DIVISIONS = 32;
const MAX_RINGS = 4;

/** How many bodies can be avoided at a time. */
export const MAX_AVOIDED = 32;

/** Makes space to look for velocities, with up to `size` samples per axis for `sampleGrid`. */
export function reserveAvoidance(world: World, size = 0) {
    world.add(Bodies, Avoider, AvoidedBodies, AvoidedWalls, VelocitySamples);
    world.get(Avoider)!.resize(1);
    world.get(AvoidedBodies)!.resize(MAX_AVOIDED);
    world.get(AvoidedWalls)!.resize(MAX_WALLS);
    reserve(world.get(VelocitySamples)!, Math.max(MAX_DIVISIONS * MAX_RINGS + 1, size * size));
}

/** Looks for a velocity for one agent at a time. Start with `startAvoidance`, add what to avoid, and then sample. */
export const avoidance = overTables(
    [Bodies, Avoider, AvoidedBodies, AvoidedWalls, VelocitySamples],
    (all, avoider, bodies, walls, { velocity: velocities, offset: offsets }) => {
        /** Starts to look for a velocity for the agent with a `Bodies`, without anything to avoid. */
        function startAvoidance(self: number) {
            for (let i = 0; i < 3; i++) {
                avoider.position[i] = all.position[self * 3 + i];
                avoider.velocity[i] = all.velocity[self * 3 + i];
                avoider.desiredVelocity[i] = all.desiredVelocity[self * 3 + i];
            }
            avoider.radius[0] = all.radius[self];
            avoider.bodyCount[0] = 0;
            avoider.wallCount[0] = 0;
        }

        /** Avoids a `Bodies`. At most `MAX_AVOIDED` per agent. */
        function avoidBody(other: number) {
            const body = avoider.bodyCount[0]++;
            const dx = all.position[other * 3] - avoider.position[0];
            const dy = all.position[other * 3 + 1] - avoider.position[1];
            const dz = all.position[other * 3 + 2] - avoider.position[2];
            const lengthSqr = dx * dx + dy * dy + dz * dz;
            const scale = lengthSqr > 0 ? 1 / Math.sqrt(lengthSqr) : 0;
            const directionX = dx * scale;
            const directionZ = dz * scale;
            const turn =
                (all.desiredVelocity[other * 3] - avoider.desiredVelocity[0]) * directionZ -
                directionX * (all.desiredVelocity[other * 3 + 2] - avoider.desiredVelocity[2]);
            const side = turn < 0.01 ? 1 : -1;
            const radius = avoider.radius[0] + all.radius[other];
            bodies.velocity[body * 2] = all.velocity[other * 3];
            bodies.velocity[body * 2 + 1] = all.velocity[other * 3 + 2];
            bodies.offset[body * 2] = dx;
            bodies.offset[body * 2 + 1] = dz;
            bodies.gap[body] = dx * dx + dz * dz - radius * radius;
            bodies.direction[body * 2] = directionX;
            bodies.direction[body * 2 + 1] = directionZ;
            bodies.side[body * 2] = -directionZ * side;
            bodies.side[body * 2 + 1] = directionX * side;
        }

        /** Avoids the wall from (`ax`, `az`) to (`bx`, `bz`). At most `MAX_WALLS` per agent. */
        function avoidWall(ax: number, az: number, bx: number, bz: number) {
            const wall = avoider.wallCount[0]++;
            const directionX = bx - ax;
            const directionZ = bz - az;
            const offsetX = avoider.position[0] - ax;
            const offsetZ = avoider.position[2] - az;
            walls.direction[wall * 2] = directionX;
            walls.direction[wall * 2 + 1] = directionZ;
            walls.offset[wall * 2] = offsetX;
            walls.offset[wall * 2 + 1] = offsetZ;
            walls.cross[wall] = directionX * offsetZ - directionZ * offsetX;
            const distance = distanceToSegmentSqr(avoider.position[0], avoider.position[2], ax, az, bx, bz);
            walls.isTouching[wall] = distance < 0.01 * 0.01 ? 1 : 0;
        }

        /** Tries velocities on a regular grid with `size` samples per axis. */
        function sampleGrid(out: Vec3, maxSpeed: number, weights: AvoidanceWeights, size: number): Vec3 {
            const { velocityBias } = weights;
            const centerX = avoider.desiredVelocity[0] * velocityBias;
            const centerZ = avoider.desiredVelocity[2] * velocityBias;
            const step = (maxSpeed * 2 * (1 - velocityBias)) / (size - 1);
            const half = (size - 1) * step * 0.5;
            let count = 0;
            for (let z = 0; z < size; z++) {
                for (let x = 0; x < size; x++) {
                    velocities[count * 2] = centerX + x * step - half;
                    velocities[count * 2 + 1] = centerZ + z * step - half;
                    count++;
                }
            }
            const best = pickBest(count, maxSpeed, maxSpeed + step / 2, weights);
            out[0] = best === -1 ? 0 : velocities[best * 2];
            out[1] = 0;
            out[2] = best === -1 ? 0 : velocities[best * 2 + 1];
            return out;
        }

        /**
         * Tries velocities on rings, and then looks closer around the best one, `depth` times. Needs fewer samples than a grid.
         */
        function sampleAdaptive(
            out: Vec3,
            maxSpeed: number,
            weights: AvoidanceWeights,
            divisions: number,
            rings: number,
            depth: number,
        ): Vec3 {
            const { velocityBias } = weights;
            const count = placeSamples(avoider.desiredVelocity[0], avoider.desiredVelocity[2], divisions, rings);
            let centerX = avoider.desiredVelocity[0] * velocityBias;
            let centerZ = avoider.desiredVelocity[2] * velocityBias;
            let radius = maxSpeed * (1 - velocityBias);
            for (let i = 0; i < depth; i++) {
                for (let j = 0; j < count; j++) {
                    velocities[j * 2] = centerX + offsets[j * 2] * radius;
                    velocities[j * 2 + 1] = centerZ + offsets[j * 2 + 1] * radius;
                }
                const best = pickBest(count, maxSpeed, maxSpeed + 0.001, weights);
                centerX = best === -1 ? 0 : velocities[best * 2];
                centerZ = best === -1 ? 0 : velocities[best * 2 + 1];
                radius *= 0.5;
            }
            out[0] = centerX;
            out[1] = 0;
            out[2] = centerZ;
            return out;
        }

        /** The first `count` samples: the one with the lowest penalty, or -1 when none of them is slower than `limit`. */
        function pickBest(count: number, maxSpeed: number, limit: number, weights: AvoidanceWeights): number {
            const bodyCount = avoider.bodyCount[0];
            const wallCount = avoider.wallCount[0];
            const { desiredVelocityWeight, currentVelocityWeight, sideWeight, impactTimeWeight, horizonTime } = weights;
            const velocityX = avoider.velocity[0];
            const velocityZ = avoider.velocity[2];
            const desiredX = avoider.desiredVelocity[0];
            const desiredZ = avoider.desiredVelocity[2];
            const inverseMaxSpeed = maxSpeed > 0 ? 1 / maxSpeed : Number.MAX_VALUE;
            const inverseHorizonTime = 1 / horizonTime;
            const limitSqr = limit * limit;
            let lowest = Number.MAX_VALUE;
            let best = -1;

            search: for (let i = 0; i < count; i++) {
                const x = velocities[i * 2];
                const z = velocities[i * 2 + 1];
                if (x * x + z * z > limitSqr) continue;
                const toDesiredX = desiredX - x;
                const toDesiredZ = desiredZ - z;
                const toDesired = Math.sqrt(toDesiredX * toDesiredX + toDesiredZ * toDesiredZ) * inverseMaxSpeed;
                const toCurrentX = velocityX - x;
                const toCurrentZ = velocityZ - z;
                const toCurrent = Math.sqrt(toCurrentX * toCurrentX + toCurrentZ * toCurrentZ) * inverseMaxSpeed;
                const desiredPenalty = desiredVelocityWeight * toDesired;
                const currentPenalty = currentVelocityWeight * toCurrent;

                // Hitting something before this makes the penalty too high.
                const left = lowest - desiredPenalty - currentPenalty;
                const earliest = (impactTimeWeight / left - 0.1) * horizonTime;
                if (earliest - horizonTime > -Number.EPSILON) continue;

                let impact = horizonTime;
                for (let wall = 0; wall < wallCount; wall++) {
                    const directionX = walls.direction[wall * 2];
                    const directionZ = walls.direction[wall * 2 + 1];
                    let time = 0;
                    if (walls.isTouching[wall] !== 0) {
                        if (directionX * z - directionZ * x < 0) continue;
                    } else {
                        // Which walls are missed is hard to predict, so this combines comparisons as numbers instead of
                        // branching. Without a direction, the times are infinite or NaN, and count as a miss.
                        const d = x * directionZ - z * directionX;
                        const inverse = 1 / d;
                        time = walls.cross[wall] * inverse;
                        const along = (x * walls.offset[wall * 2 + 1] - z * walls.offset[wall * 2]) * inverse;
                        const isHit = +(time >= 0) & +(time <= 1) & +(along >= 0) & +(along <= 1) & +(Math.abs(d) >= 1e-6);
                        if (isHit === 0) continue;
                    }
                    // Walls can be approached more than agents.
                    time *= 2;
                    if (time < impact) impact = time;
                }
                if (impact < earliest) continue;

                // Assume that the other agent does half of the work ("reciprocal velocity obstacles").
                const relativeX = x * 2 - velocityX;
                const relativeZ = z * 2 - velocityZ;
                for (let body = 0; body < bodyCount; body++) {
                    const dx = relativeX - bodies.velocity[body * 2];
                    const dz = relativeZ - bodies.velocity[body * 2 + 1];
                    const gap = bodies.gap[body];
                    const b = dx * bodies.offset[body * 2] + dz * bodies.offset[body * 2 + 1];
                    const a = dx * dx + dz * dz;
                    const d = b * b - a * gap;
                    // Most are moving apart, or miss each other.
                    if (((+(b <= 0) & +(gap > 0)) | +(d < 0) | +(a < 0.0001)) !== 0) continue;
                    const root = Math.sqrt(d);
                    const inverse = 1 / a;
                    let time = (b - root) * inverse;
                    if (time < 0) {
                        // They already overlap.
                        if ((b + root) * inverse <= 0) continue;
                        time = -time * 0.5;
                    }
                    if (time < impact) {
                        if (time < earliest) continue search;
                        impact = time;
                    }
                }

                // How much it goes to the wrong side of each, from 0 to 1.
                let side = 0;
                for (let body = 0; body < bodyCount; body++) {
                    const dx = relativeX - bodies.velocity[body * 2];
                    const dz = relativeZ - bodies.velocity[body * 2 + 1];
                    const ahead = (bodies.direction[body * 2] * dx + bodies.direction[body * 2 + 1] * dz) * 0.5 + 0.5;
                    const beside = (bodies.side[body * 2] * dx + bodies.side[body * 2 + 1] * dz) * 2;
                    side += Math.min(Math.max(Math.min(ahead, beside), 0), 1);
                }
                if (bodyCount > 0) side /= bodyCount;

                const impactPenalty = impactTimeWeight * (1 / (0.1 + impact * inverseHorizonTime));
                const penalty = desiredPenalty + currentPenalty + sideWeight * side + impactPenalty;
                if (penalty < lowest) {
                    lowest = penalty;
                    best = i;
                }
            }
            return best;
        }

        /** Places samples on rings around the origin, lined up with a direction. Returns how many. */
        function placeSamples(x: number, z: number, divisionCount: number, ringCount: number): number {
            const divisions = Math.min(Math.max(divisionCount, 1), MAX_DIVISIONS);
            const rings = Math.min(Math.max(ringCount, 1), MAX_RINGS);
            if (divisions !== avoider.divisions[0]) {
                const angle = (1 / divisions) * Math.PI * 2;
                avoider.divisions[0] = divisions;
                avoider.turn[0] = Math.cos(angle);
                avoider.turn[1] = Math.sin(angle);
                avoider.halfTurn[0] = Math.cos(angle * 0.5);
                avoider.halfTurn[1] = Math.sin(angle * 0.5);
            }
            const cos = avoider.turn[0];
            const sin = avoider.turn[1];
            const halfCos = avoider.halfTurn[0];
            const halfSin = avoider.halfTurn[1];
            const length = Math.sqrt(x * x + z * z);
            const scale = length === 0 ? 1 : 1 / length;
            const directionX = x * scale;
            const directionZ = z * scale;

            // The first point stays at the center. The others are rounded, like in a Float32Array.
            offsets[0] = 0;
            offsets[1] = 0;
            let count = 2;
            for (let ring = 0; ring < rings; ring++) {
                const radius = (rings - ring) / rings;
                const isBetween = ring % 2 !== 0;
                const startX = isBetween ? directionX * halfCos - directionZ * halfSin : directionX;
                const startZ = isBetween ? directionX * halfSin + directionZ * halfCos : directionZ;
                let rightX = Math.fround(startX * radius);
                let rightZ = Math.fround(startZ * radius);
                let leftX = rightX;
                let leftZ = rightZ;
                offsets[count++] = rightX;
                offsets[count++] = rightZ;
                for (let i = 1; i < divisions; i++) {
                    if (i % 2 !== 0 && i < divisions - 1) {
                        const turned = Math.fround(rightX * cos + rightZ * sin);
                        rightZ = Math.fround(-rightX * sin + rightZ * cos);
                        rightX = turned;
                        offsets[count++] = rightX;
                        offsets[count++] = rightZ;
                    } else {
                        const turned = Math.fround(leftX * cos - leftZ * sin);
                        leftZ = Math.fround(leftX * sin + leftZ * cos);
                        leftX = turned;
                        offsets[count++] = leftX;
                        offsets[count++] = leftZ;
                    }
                }
            }
            return count >> 1;
        }

        return { startAvoidance, avoidBody, avoidWall, sampleGrid, sampleAdaptive };
    },
);
