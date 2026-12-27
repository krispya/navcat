import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import type { int } from '../shared/integers';
import { overTables, rowsOf } from '../shared/tables';
import { reserveSpans, SPAN, SPAN_MAX_HEIGHT, spanAdder } from './heightfield';
import { recordTime } from './logs';
import { Cell, Heightfield, SolidSlot, SolidSlots } from './traits';

// A triangle that is clipped by up to 4 planes has at most 7 vertices, plus one for a vertex on the dividing line.
const MAX_VERTICES = 8;

/** x, y and z of the vertices of the triangle, or of what is left of it after cutting off rows. */
const POLYGON = new Float64Array(MAX_VERTICES * 3);
const POLYGON_REST = new Float64Array(MAX_VERTICES * 3);
/** the part in one row of cells: x, y and z */
const ROW = new Float64Array(MAX_VERTICES * 3);
/** what is left of the row after cutting off cells: x and y */
const SLICE = new Float64Array(MAX_VERTICES * 2);
const SLICE_REST = new Float64Array(MAX_VERTICES * 2);
/** the lowest and highest y of the last cell that was cut off */
const CELL = new Float64Array(8);
/** The grid that is rasterized to: the x and y it starts at, its height, the size of a cell and 1 divided by its height. */
const GRID = new Float64Array(5);
const ORIGIN_X = 0;
const ORIGIN_Y = 1;
const SIZE_Y = 2;
const CELL_SIZE = 3;
const INVERSE_CELL_HEIGHT = 4;

/** Rasterizes an indexed triangle mesh. `areas` has the area of each triangle. */
export function rasterizeTriangles(
    world: World,
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    areas: Uint8Array,
    mergeThreshold: number,
) {
    recordTime(world, 'rasterize triangles', () => {
        const heightfield = world.get(Heightfield)!;
        let target = getTarget(world);
        for (let i = 0; i < areas.length; i++) {
            for (let corner = 0; corner < 3; corner++) {
                const v = indices[i * 3 + corner] * 3;
                POLYGON[corner * 3] = positions[v];
                POLYGON[corner * 3 + 1] = positions[v + 1];
                POLYGON[corner * 3 + 2] = positions[v + 2];
            }
            target = rasterize(world, target, heightfield, areas[i], mergeThreshold);
        }
    });
}

/** Rasterizes one triangle. */
export function rasterizeTriangle(world: World, a: Vec3, b: Vec3, c: Vec3, area: number, mergeThreshold: number) {
    POLYGON.set(a, 0);
    POLYGON.set(b, 3);
    POLYGON.set(c, 6);
    rasterize(world, getTarget(world), world.get(Heightfield)!, area, mergeThreshold);
}

/** The loops that add spans to a heightfield, and how many rows there are for spans. Both change when there is more space. */
type Target = ReturnType<typeof rasterLoops> & { rows: number };

function getTarget(world: World): Target {
    return { ...rasterLoops(world), rows: rowsOf(world, SolidSlot) };
}

/** Rasterizes the triangle in `POLYGON`. Returns the target for the next one. */
function rasterize(
    world: World,
    target: Target,
    {
        width,
        height,
        bounds,
        cellSize,
        cellHeight,
    }: { width: number; height: number; bounds: Box3; cellSize: number; cellHeight: number },
    area: number,
    mergeThreshold: number,
): Target {
    const inverseCellSize = 1 / cellSize;
    const minZ = Math.min(POLYGON[2], POLYGON[5], POLYGON[8]);
    const maxZ = Math.max(POLYGON[2], POLYGON[5], POLYGON[8]);
    if (
        minZ > bounds[5] ||
        maxZ < bounds[2] ||
        Math.min(POLYGON[0], POLYGON[3], POLYGON[6]) > bounds[3] ||
        Math.max(POLYGON[0], POLYGON[3], POLYGON[6]) < bounds[0] ||
        Math.min(POLYGON[1], POLYGON[4], POLYGON[7]) > bounds[4] ||
        Math.max(POLYGON[1], POLYGON[4], POLYGON[7]) < bounds[1]
    ) {
        return target;
    }

    // Start at -1 instead of 0, to cut the polygon properly at the start of the grid.
    const originZ = bounds[2];
    const z0 = Math.max(-1, Math.min(height - 1, Math.floor((minZ - originZ) * inverseCellSize)));
    const z1 = Math.max(0, Math.min(height - 1, Math.floor((maxZ - originZ) * inverseCellSize)));

    // A row adds at most one span to each of its cells, and the loops add them without checking that there is space.
    let space = target.rows - target.countUsed();
    GRID[ORIGIN_X] = bounds[0];
    GRID[ORIGIN_Y] = bounds[1];
    GRID[SIZE_Y] = bounds[4] - bounds[1];
    GRID[CELL_SIZE] = cellSize;
    GRID[INVERSE_CELL_HEIGHT] = 1 / cellHeight;
    let count = 3;
    for (let z = z0; z <= z1 && count > 0; z++) {
        // Cut off the row, and keep the rest for the next ones.
        const isOdd = ((z - z0) & 1) !== 0;
        const polygon = isOdd ? POLYGON_REST : POLYGON;
        const offset = originZ + z * cellSize + cellSize;
        if (space < width) {
            reserveSpans(world, width);
            target = getTarget(world);
            space = target.rows - target.countUsed();
        }
        space -= width;
        if (z === z1 && maxZ <= offset) {
            // Everything that is left is in this row.
            if (count >= 3) target.rasterizeRow(polygon, count, width, z, area, mergeThreshold);
            return target;
        }
        const counts = cutRow(polygon, count, isOdd ? POLYGON : POLYGON_REST, offset);
        count = counts >> 8;
        const rowCount = counts & 0xff;
        if (rowCount >= 3 && z >= 0) target.rasterizeRow(ROW, rowCount, width, z, area, mergeThreshold);
    }
    return target;
}

/**
 * Splits a convex polygon at a z, into the part below in `ROW` and the part above in `rest`. Returns the number of vertices
 * in `ROW`, and 256 times the number in `rest`.
 */
function cutRow(polygon: Float64Array, count: number, rest: Float64Array, offset: number): number {
    let below = 0;
    let above = 0;
    let bx = polygon[count * 3 - 3];
    let by = polygon[count * 3 - 2];
    let bz = polygon[count * 3 - 1];
    let deltaB = offset - bz;
    for (let i = 0; i < count * 3; i += 3) {
        const ax = polygon[i];
        const ay = polygon[i + 1];
        const az = polygon[i + 2];
        const deltaA = offset - az;
        let isBelow = deltaA >= 0;
        let isAbove = deltaA <= 0;
        if (isBelow !== deltaB >= 0) {
            // The edge crosses the dividing line. The crossing goes to both parts.
            const s = deltaB / (deltaB - deltaA);
            const x = bx + (ax - bx) * s;
            const y = by + (ay - by) * s;
            const z = bz + (az - bz) * s;
            ROW[below] = x;
            ROW[below + 1] = y;
            ROW[below + 2] = z;
            below += 3;
            rest[above] = x;
            rest[above + 1] = y;
            rest[above + 2] = z;
            above += 3;
            // A vertex on the dividing line was just added.
            if (deltaA === 0) isBelow = isAbove = false;
        }
        if (isBelow) {
            ROW[below] = ax;
            ROW[below + 1] = ay;
            ROW[below + 2] = az;
            below += 3;
        }
        if (isAbove) {
            rest[above] = ax;
            rest[above + 1] = ay;
            rest[above + 2] = az;
            above += 3;
        }
        bx = ax;
        by = ay;
        bz = az;
        deltaB = deltaA;
    }
    return below / 3 + (above / 3) * 256;
}

/**
 * Cuts the part with an x up to `offset` off the polygon in `SLICE`. Returns the number of vertices of that part, 16 times
 * the number of vertices of the rest, and 256 if the rest now starts with the two vertices on the cut.
 */
function cutCell(count: number, offset: number): number {
    let below = 0;
    let above = 0;
    let bottom = Number.POSITIVE_INFINITY;
    let top = Number.NEGATIVE_INFINITY;
    // Where the polygon goes from above the cut to below it.
    let start = -1;
    if (count === 0) return 0;
    let bx = SLICE[count * 2 - 2];
    let by = SLICE[count * 2 - 1];
    let deltaB = offset - bx;
    for (let i = 0; i < count * 2; i += 2) {
        const ax = SLICE[i];
        const ay = SLICE[i + 1];
        const deltaA = offset - ax;
        let isBelow = deltaA >= 0;
        let isAbove = deltaA <= 0;
        if (isBelow !== deltaB >= 0) {
            const s = deltaB / (deltaB - deltaA);
            const y = by + (ay - by) * s;
            below++;
            bottom = Math.min(bottom, y);
            top = Math.max(top, y);
            if (isBelow) start = above;
            SLICE_REST[above] = bx + (ax - bx) * s;
            SLICE_REST[above + 1] = y;
            above += 2;
            // A vertex on the cut was just added.
            if (deltaA === 0) isBelow = isAbove = false;
        }
        if (isBelow) {
            below++;
            bottom = Math.min(bottom, ay);
            top = Math.max(top, ay);
        }
        if (isAbove) {
            SLICE_REST[above] = ax;
            SLICE_REST[above + 1] = ay;
            above += 2;
        }
        bx = ax;
        by = ay;
        deltaB = deltaA;
    }
    CELL[0] = bottom;
    CELL[1] = top;

    // The order of the vertices matters, but not which one is first.
    const isCut = start >= 0 && above >= 6;
    let from = isCut ? start : 0;
    for (let i = 0; i < above; i += 2) {
        SLICE[i] = SLICE_REST[from];
        SLICE[i + 1] = SLICE_REST[from + 1];
        from += 2;
        if (from === above) from = 0;
    }
    return below | (above << 3) | (isCut ? 256 : 0);
}

const rasterLoops = overTables([Cell, SolidSlot, SolidSlots], (_cells, _spans, { end }, world) => {
    const addSpan = spanAdder(world);

    /** How many rows for spans were used so far. */
    function countUsed(): number {
        return end[0] / SPAN;
    }

    /** Adds a span for every cell that a polygon inside a row touches. */
    function rasterizeRow(polygon: Float64Array, count: int, width: int, z: int, area: int, mergeThreshold: int) {
        const cellSize = GRID[CELL_SIZE];
        const inverseCellSize = 1 / cellSize;
        const originX = GRID[ORIGIN_X];
        let minX = Number.POSITIVE_INFINITY;
        let maxX = Number.NEGATIVE_INFINITY;
        for (let i = 0; i < count; i++) {
            const x = polygon[i * 3];
            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            SLICE[i * 2] = x;
            SLICE[i * 2 + 1] = polygon[i * 3 + 1];
        }
        const x0 = Math.floor((minX - originX) * inverseCellSize);
        const x1 = Math.max(0, Math.min(width - 1, Math.floor((maxX - originX) * inverseCellSize)));
        if (maxX < originX || x0 >= width) return;

        let x = Math.max(-1, x0);
        while (x <= x1) {
            const offset = originX + x * cellSize + cellSize;
            if (x === x1 && maxX <= offset) {
                // Everything that is left is in this cell.
                let bottom = Number.POSITIVE_INFINITY;
                let top = Number.NEGATIVE_INFINITY;
                for (let i = 1; i < count * 2; i += 2) {
                    bottom = Math.min(bottom, SLICE[i]);
                    top = Math.max(top, SLICE[i]);
                }
                if (count >= 3) addCell(x + z * width, bottom, top, area, mergeThreshold);
                return;
            }
            const counts = cutCell(count, offset);
            count = (counts >> 4) & 0xf;
            if ((counts & 0xf) >= 3 && x >= 0) addCell(x + z * width, CELL[0], CELL[1], area, mergeThreshold);
            x++;
            if (counts >> 8 !== 0) x = rasterizeStrip(count, x, x1, z * width, area, mergeThreshold);
        }
    }

    /**
     * Adds spans from cell `x` on, until a cell that contains a corner of the polygon in `SLICE`. Returns the x of that cell.
     *
     * These cells have 4 vertices: where the last cut crossed two edges, and where the next one does. So only those two edges
     * are needed, and most cells are done here.
     */
    function rasterizeStrip(count: int, x: int, x1: int, row: int, area: int, mergeThreshold: int): number {
        const cellSize = GRID[CELL_SIZE];
        const originX = GRID[ORIGIN_X];
        // Where the last cut crossed the polygon, and the vertices before and after that.
        let startX = SLICE[0];
        let startY = SLICE[1];
        let endX = SLICE[2];
        let endY = SLICE[3];
        const afterX = SLICE[4];
        const afterY = SLICE[5];
        const beforeX = SLICE[count * 2 - 2];
        const beforeY = SLICE[count * 2 - 1];
        let cornerX = afterX;
        for (let i = 6; i < count * 2; i += 2) cornerX = Math.min(cornerX, SLICE[i]);

        for (; x <= x1; x++) {
            const offset = originX + x * cellSize + cellSize;
            if (!(offset < cornerX && startX < offset && endX < offset)) break;
            // These are the same steps as in `cutCell`, which has to give the same rounding errors.
            const deltaBefore = offset - beforeX;
            const s = deltaBefore / (deltaBefore - (offset - startX));
            const nextStartX = beforeX + (startX - beforeX) * s;
            const nextStartY = beforeY + (startY - beforeY) * s;
            const deltaEnd = offset - endX;
            const t = deltaEnd / (deltaEnd - (offset - afterX));
            const nextEndX = endX + (afterX - endX) * t;
            const nextEndY = endY + (afterY - endY) * t;
            const bottom = Math.min(Math.min(startY, endY), Math.min(nextStartY, nextEndY));
            const top = Math.max(Math.max(startY, endY), Math.max(nextStartY, nextEndY));
            startX = nextStartX;
            startY = nextStartY;
            endX = nextEndX;
            endY = nextEndY;
            addCell(row + x, bottom, top, area, mergeThreshold);
        }
        SLICE[0] = startX;
        SLICE[1] = startY;
        SLICE[2] = endX;
        SLICE[3] = endY;
        return x;
    }

    /** Adds a span from `bottom` to `top` in world space, snapped to the height grid. */
    /* @inline */ function addCell(column: int, bottom: number, top: number, area: int, mergeThreshold: int) {
        const inverseCellHeight = GRID[INVERSE_CELL_HEIGHT];
        const minY = GRID[ORIGIN_Y];
        const sizeY = GRID[SIZE_Y];
        if (top - minY < 0 || bottom - minY > sizeY) return;
        const min = Math.min(SPAN_MAX_HEIGHT, Math.floor(Math.max(bottom - minY, 0) * inverseCellHeight));
        const max = Math.max(min + 1, Math.min(SPAN_MAX_HEIGHT, Math.ceil(Math.min(top - minY, sizeY) * inverseCellHeight)));
        addSpan(column, min | 0, max | 0, area, mergeThreshold);
    }

    return { countUsed, rasterizeRow };
});
