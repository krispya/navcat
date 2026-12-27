import { Index, R, Self, system } from 'koota';
import { columnsOf, reserveColumns, rowsOf } from '../shared/tables';
import { Agent, AgentOrder, Body, GridBody, Motion, NearbyBody, Slot, Walking } from './traits';

const byOrder = ({ order }: Readonly<{ order: number }>) => order;

/** Gives every agent a slot, which is the row of its `Body`: its place when the agents are sorted by the order they were added in. */
export const assignSlots = system((world) => {
    const agents = world.query(AgentOrder, Slot);
    if (agents.length === 0) return;
    reserveColumns(world, agents.length, Body);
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
    const count = world.query(Slot).length;
    if (count === 0) return;
    const { position, velocity, radius, height, queryRange, nearby: ranges } = columnsOf(world, Body);
    const { cell: cells, body: slots, position: gridPositions, height: gridHeights } = reserveColumns(world, count, GridBody);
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
    let { body: nearby, distanceSqr: distances } = reserveColumns(world, walking, NearbyBody);
    let capacity = rowsOf(world, NearbyBody);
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
        if (found + walking > capacity) {
            ({ body: nearby, distanceSqr: distances } = reserveColumns(world, found + walking, NearbyBody));
            capacity = rowsOf(world, NearbyBody);
        }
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
