import { Not, R, Self, system } from 'koota';
import { type Vec3, vec3 } from 'math';
import { NO_REF } from '../../nav-mesh/nodes';
import { NavMesh } from '../../nav-mesh/traits';
import { POINT_OFF_MESH } from '../../query/straight-path';
import { moveOverOffMeshConnection } from '../corridor';
import { Agent, Corners, Corridor, Crossing, Idle, Locomotion, Motion, Steered, Walking } from '../traits';

/** Seconds to cross an off-mesh connection. */
const CROSSING_DURATION = 0.5;

const end = vec3.create();

/** Starts to cross an off-mesh connection when an agent reaches it. */
export const enterOffMeshConnections = system((world) => {
    const navMesh = world.get(NavMesh)!;
    world
        .query(Walking, Not(Idle), Not(Steered), R(Agent), R(Corners), R(Motion), Corridor, Self)
        .each(({ radius }, { count, positions, refs, flags }, motion, corridor, agent) => {
            if (count === 0 || (flags.at(count - 1) & POINT_OFF_MESH) === 0) return;
            const dx = positions.at(count * 3 - 3) - motion.position.$0;
            const dz = positions.at(count * 3 - 1) - motion.position.$2;
            if (dx * dx + dz * dz >= radius * 2.25 * (radius * 2.25)) return;
            const connection = refs.at(count - 1);
            if (connection === NO_REF || !moveOverOffMeshConnection(end, navMesh, corridor.path, connection)) return;
            corridor.position.write(end);
            const start: Vec3 = [motion.position.$0, motion.position.$1, motion.position.$2];
            Locomotion.enter(agent, Crossing({ start, end: [end[0], end[1], end[2]], connection }));
        });
});

/** Moves agents over off-mesh connections. */
export const crossOffMeshConnections = system((world, dt: number) => {
    world
        .query(Crossing, R(Agent), Motion, Self)
        .each((crossing, { autoTraverseOffMeshConnections }, { position, velocity, desiredVelocity }, agent) => {
            if (!autoTraverseOffMeshConnections) return;
            crossing.time += dt;
            const { start, end } = crossing;
            const isDone = crossing.time >= CROSSING_DURATION;
            const t = crossing.time / CROSSING_DURATION;
            for (let i = 0; i < 3; i++) {
                position.set(i, isDone ? end.at(i) : start.at(i) + t * (end.at(i) - start.at(i)));
                velocity.set(i, 0);
                desiredVelocity.set(i, 0);
            }
            if (isDone) Locomotion.enter(agent, Walking);
        });
});
