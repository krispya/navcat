import type { World } from 'koota';
import type { Vec3 } from 'math';
import { SPAN_MAX_HEIGHT } from './grid';
import type { Column, Shape } from './shapes';
import { addSpan } from './spans';
import { Heightfield } from './traits';

function createColumn(): Column {
    const corners = Array.from({ length: 4 }, (): Vec3 => [0, 0, 0]);
    return { minX: 0, minZ: 0, maxX: 0, maxZ: 0, baseY: 0, bottom: 0, top: 0, corners };
}

/** Moves a column to another cell. Nothing of it is inside of the shape yet. */
function moveColumn(column: Column, minX: number, minZ: number, size: number, baseY: number) {
    column.minX = minX;
    column.minZ = minZ;
    column.maxX = minX + size;
    column.maxZ = minZ + size;
    column.baseY = baseY;
    column.bottom = Number.POSITIVE_INFINITY;
    column.top = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < 4; i++) {
        const corner = column.corners[i];
        corner[0] = i === 1 || i === 2 ? column.maxX : column.minX;
        corner[1] = baseY;
        corner[2] = i >= 2 ? column.maxZ : column.minZ;
    }
}

/** Adds a span to every column of the grid that has a part inside of a shape. */
export function addShape(world: World, { bounds, intersect }: Shape, area: number, mergeThreshold: number) {
    const { bounds: b, cellSize, cellHeight, width, height } = world.get(Heightfield)!;
    const minX = Math.max(bounds[0], b[0]);
    const minZ = Math.max(bounds[2], b[2]);
    const maxX = Math.min(bounds[3], b[3]);
    const maxZ = Math.min(bounds[5], b[5]);
    if (maxX <= minX || maxZ <= minZ || bounds[4] <= bounds[1] || bounds[1] > b[4] || bounds[4] < b[1]) return;

    const inverseCellSize = 1 / cellSize;
    const inverseCellHeight = 1 / cellHeight;
    const x0 = Math.floor((minX - b[0]) * inverseCellSize);
    const z0 = Math.floor((minZ - b[2]) * inverseCellSize);
    const x1 = Math.min(width - 1, Math.floor((maxX - b[0]) * inverseCellSize));
    const z1 = Math.min(height - 1, Math.floor((maxZ - b[2]) * inverseCellSize));
    const column = createColumn();
    for (let x = x0; x <= x1; x++) {
        for (let z = z0; z <= z1; z++) {
            moveColumn(column, x * cellSize + b[0], z * cellSize + b[2], cellSize, b[1]);
            intersect(column);
            // Skip parts of the shape below the heightfield.
            if (column.bottom > column.top || column.top < b[1]) continue;
            let min = Math.floor((column.bottom - b[1]) * inverseCellHeight);
            let max = Math.ceil((column.top - b[1]) * inverseCellHeight);
            if (min === max) continue;
            min = Math.max(0, Math.min(SPAN_MAX_HEIGHT, min));
            max = Math.max(min + 1, Math.min(SPAN_MAX_HEIGHT, max));
            addSpan(world, x + z * width, min, max, area, mergeThreshold);
        }
    }
}
