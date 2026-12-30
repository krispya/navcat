import { Index, R, Self, system } from 'koota';
import { reserve } from '../shared/tables';
import { Agent, AgentOrder, Bodies, GridBodies, Motion, NearbyBodies, Slot, Walking } from './traits';

const byOrder = ({ order }: Readonly<{ order: number }>) => order;

/** Gives every agent a slot, which is the row of its `Bodies`: its place when the agents are sorted by the order they were added in. */
export const assignSlots = system((world) => {
    const agents = world.query(AgentOrder, Slot);
    world.get(Bodies)!.resize(agents.length);
    if (agents.length === 0) return;
    // Agents are in more than one table when they have different traits, and move when another one is removed.
    agents
        .sortBy(AgentOrder, byOrder)
        .select(Index, Slot)
        .each((index, slot) => {
            slot.index = index;
        });
});

/** Leaves enough space for the slot in the key of an agent. */
const SLOTS = 2 ** 21;

/** Copies the bodies, and finds the ones near each other with a grid. */
export const findNeighbours = system((world) => {
    const { count, columns: bodies } = world.get(Bodies)!;
    if (count === 0) return;
    const { position, velocity, radius, height, queryRange, nearby: ranges } = bodies;
    const grid = world.get(GridBodies)!;
    grid.resize(count);
    const { cell: cells, body: slots, position: gridPositions, height: gridHeights } = grid.columns;
    ranges.fill(0, 0, count * 2);

    let walkingCount = 0;
    world.query(R(Motion), R(Agent), R(Slot), Self).each((motion, size, { index: slot }, agent) => {
        position[slot * 3] = motion.position.$0;
        position[slot * 3 + 1] = motion.position.$1;
        position[slot * 3 + 2] = motion.position.$2;
        velocity[slot * 3] = motion.velocity.$0;
        velocity[slot * 3 + 1] = motion.velocity.$1;
        velocity[slot * 3 + 2] = motion.velocity.$2;
        radius[slot] = size.radius;
        height[slot] = size.height;
        queryRange[slot] = size.collisionQueryRange;
        if (agent.has(Walking)) slots[walkingCount++] = slot;
    });
    // Koota keeps a total that a walk counts in a field of an object, and what its callback assigns in the closure. The loops
    // below only read locals: V8 would read those again for every agent in a cell.
    const walking = walkingCount;
    let minX = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let cellSize = 0;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        minX = Math.min(minX, position[slot * 3]);
        minZ = Math.min(minZ, position[slot * 3 + 2]);
        maxX = Math.max(maxX, position[slot * 3]);
        cellSize = Math.max(cellSize, queryRange[slot]);
    }
    if (cellSize < 0.01) return;

    // Sort the agents by cell and slot. The cells are as large as the largest range, so everything in range is in the
    // cells around an agent.
    const width = Math.ceil((maxX - minX) / cellSize) + 1;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        const x = Math.trunc((position[slot * 3] - minX) / cellSize);
        const z = Math.trunc((position[slot * 3 + 2] - minZ) / cellSize);
        cells[i] = (z * width + x) * SLOTS + slot;
    }
    cells.subarray(0, walking).sort();
    for (let i = 0; i < walking; i++) {
        const cell = Math.floor(cells[i] / SLOTS);
        const slot = cells[i] - cell * SLOTS;
        cells[i] = cell;
        slots[i] = slot;
        gridPositions[i * 3] = position[slot * 3];
        gridPositions[i * 3 + 1] = position[slot * 3 + 1];
        gridPositions[i * 3 + 2] = position[slot * 3 + 2];
        gridHeights[i] = height[slot];
    }

    let found = 0;
    const nearbyBodies = world.get(NearbyBodies)!;
    let { body: nearby, distanceSqr: distances } = nearbyBodies.columns;
    let firstRowStart = 0;
    let secondRowStart = 0;
    let thirdRowStart = 0;
    for (let i = 0; i < walking; i++) {
        const slot = slots[i];
        const x = gridPositions[i * 3];
        const y = gridPositions[i * 3 + 1];
        const z = gridPositions[i * 3 + 2];
        const ownHeight = gridHeights[i];
        const rangeSqr = queryRange[slot] * queryRange[slot];
        const column = Math.trunc((x - minX) / cellSize);
        const left = cells[i] - Math.min(column, 1);
        const right = cells[i] + Math.min(width - 1 - column, 1);
        if (reserve(nearbyBodies, found + walking)) ({ body: nearby, distanceSqr: distances } = nearbyBodies.columns);
        ranges[slot * 2] = found;
        for (let row = 0; row < 3; row++) {
            // The agents are visited in the order of the grid, so the start of a row of cells only moves forward.
            const firstCell = left + (row - 1) * width;
            const lastCell = right + (row - 1) * width;
            let j = row === 0 ? firstRowStart : row === 1 ? secondRowStart : thirdRowStart;
            while (j < walking && cells[j] < firstCell) j++;
            if (row === 0) firstRowStart = j;
            else if (row === 1) secondRowStart = j;
            else thirdRowStart = j;
            for (; j < walking && cells[j] <= lastCell; j++) {
                const dx = x - gridPositions[j * 3];
                const dy = y - gridPositions[j * 3 + 1];
                const dz = z - gridPositions[j * 3 + 2];
                const distanceSqr = dx * dx + dy * dy + dz * dz;
                // Which agents in the cells are in range is hard to predict. So every one is written, and only the ones that
                // are in range stay: the next one goes to the same place otherwise. There is space for all agents.
                nearby[found] = slots[j];
                distances[found] = distanceSqr;
                // Skip agents above or below, for example on another floor.
                const isApart = Math.abs(dy) >= (ownHeight + gridHeights[j]) / 2;
                found += 1 - (+(distanceSqr >= rangeSqr) | +(j === i) | +isApart);
            }
        }
        ranges[slot * 2 + 1] = found;
    }
});

/** Speeds agents up or slows them down, and moves them. */
export const integrate = system((world, dt: number) => {
    world.query(Walking, R(Agent), Motion).each(({ maxAcceleration }, { position, velocity, newVelocity }) => {
        const maxChange = maxAcceleration * dt;
        let x = newVelocity.$0 - velocity.$0;
        let y = newVelocity.$1 - velocity.$1;
        let z = newVelocity.$2 - velocity.$2;
        const change = Math.sqrt(x * x + y * y + z * z);
        if (change > maxChange) {
            const scale = maxChange / change;
            x *= scale;
            y *= scale;
            z *= scale;
        }
        x += velocity.$0;
        y += velocity.$1;
        z += velocity.$2;
        if (Math.sqrt(x * x + y * y + z * z) > 0.0001) {
            position.$0 += x * dt;
            position.$1 += y * dt;
            position.$2 += z * dt;
        } else {
            x = 0;
            y = 0;
            z = 0;
        }
        velocity.$0 = x;
        velocity.$1 = y;
        velocity.$2 = z;
    });
});

const COLLISION_ITERATIONS = 4;
const COLLISION_RESOLVE_FACTOR = 0.7;

/** Pushes overlapping agents apart. */
export const resolveCollisions = system((world) => {
    const count = world.query(Slot).length;
    if (count === 0) return;
    const {
        position: positions,
        desiredVelocity: desired,
        radius: radii,
        isWalking,
        nearby: ranges,
        displacement: displacements,
    } = world.get(Bodies)!.columns;
    world.query(R(Slot), R(Motion), Self).each(({ index: slot }, { position }, agent) => {
        positions[slot * 3] = position.$0;
        positions[slot * 3 + 1] = position.$1;
        positions[slot * 3 + 2] = position.$2;
        isWalking[slot] = +agent.has(Walking);
    });
    const { body: neighbours } = world.get(NearbyBodies)!.columns;
    for (let iteration = 0; iteration < COLLISION_ITERATIONS; iteration++) {
        for (let slot = 0; slot < count; slot++) {
            const x = positions[slot * 3];
            const z = positions[slot * 3 + 2];
            const radius = radii[slot];
            let displacementX = 0;
            let displacementZ = 0;
            let hits = 0;
            // Agents that just entered an off-mesh connection push others, but aren't pushed.
            const end = isWalking[slot] === 1 ? ranges[slot * 2 + 1] : 0;
            for (let i = ranges[slot * 2]; i < end; i++) {
                const neighbour = neighbours[i];
                let dx = x - positions[neighbour * 3];
                let dz = z - positions[neighbour * 3 + 2];
                const distanceSqr = dx * dx + dz * dz;
                const reach = radius + radii[neighbour];
                if (distanceSqr > reach * reach) continue;
                const distance = Math.sqrt(distanceSqr);
                let push = 0.01;
                if (distance < 0.0001) {
                    // On top of each other. Step to different sides.
                    const side = slot > neighbour ? 1 : -1;
                    dx = -desired[slot * 3 + 2] * side;
                    dz = desired[slot * 3] * side;
                } else {
                    push = (1 / distance) * ((reach - distance) * 0.5) * COLLISION_RESOLVE_FACTOR;
                }
                displacementX += dx * push;
                displacementZ += dz * push;
                hits++;
            }
            displacements[slot * 2] = hits > 0 ? displacementX * (1 / hits) : 0;
            displacements[slot * 2 + 1] = hits > 0 ? displacementZ * (1 / hits) : 0;
        }
        for (let slot = 0; slot < count; slot++) {
            positions[slot * 3] += displacements[slot * 2];
            positions[slot * 3 + 2] += displacements[slot * 2 + 1];
        }
    }
});
