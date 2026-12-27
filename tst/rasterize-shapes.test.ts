import type { Vec3 } from 'math';
import { describe, expect, test } from 'vitest';
import {
    BuildContext,
    createHeightfield,
    type Heightfield,
    rasterizeBox,
    rasterizeCapsule,
    rasterizeConvex,
    rasterizeCylinder,
    rasterizeSphere,
} from '../src';

const SIZE = 40;
const CELL_SIZE = 0.25;
const CELL_HEIGHT = 0.1;
const SAMPLES = 4;

type Shape = {
    min: Vec3;
    max: Vec3;
    contains: (x: number, y: number, z: number) => boolean;
    rasterize: (heightfield: Heightfield, ctx: ReturnType<typeof BuildContext.create>) => void;
};

/** compares the rasterized spans with the shape itself, sampled at a grid of points inside each cell */
const compareWithSamples = (shape: Shape) => {
    const heightfield = createHeightfield(SIZE, SIZE, [0, 0, 0, 10, 10, 10], CELL_SIZE, CELL_HEIGHT);
    shape.rasterize(heightfield, BuildContext.create());

    let cells = 0;
    let missing = 0;
    let worst = 0;

    for (let z = Math.floor(shape.min[2] / CELL_SIZE); z <= Math.floor(shape.max[2] / CELL_SIZE); z++) {
        for (let x = Math.floor(shape.min[0] / CELL_SIZE); x <= Math.floor(shape.max[0] / CELL_SIZE); x++) {
            let min = Infinity;
            let max = -Infinity;
            for (let i = 0; i <= SAMPLES; i++) {
                for (let j = 0; j <= SAMPLES; j++) {
                    for (let y = shape.min[1]; y <= shape.max[1]; y += 0.02) {
                        if (shape.contains((x + i / SAMPLES) * CELL_SIZE, y, (z + j / SAMPLES) * CELL_SIZE)) {
                            min = Math.min(min, y);
                            max = Math.max(max, y);
                        }
                    }
                }
            }
            // a cell the shape barely touches may round to an empty span
            if (max - min < 0.05) continue;
            cells++;
            const span = heightfield.spans[x + z * SIZE];
            if (!span) {
                missing++;
                continue;
            }
            worst = Math.max(worst, span.min * CELL_HEIGHT - min, max - span.max * CELL_HEIGHT);
        }
    }

    return { cells, missing, worst };
};

const around = (points: Vec3[], radius: number): { min: Vec3; max: Vec3 } => ({
    min: [0, 1, 2].map((i) => Math.min(...points.map((p) => p[i])) - radius) as Vec3,
    max: [0, 1, 2].map((i) => Math.max(...points.map((p) => p[i])) + radius) as Vec3,
});

/** position along the segment, and squared distance from it at that position */
const segment = (start: Vec3, end: Vec3, x: number, y: number, z: number, clampToEnds: boolean) => {
    const [dx, dy, dz] = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
    let t = ((x - start[0]) * dx + (y - start[1]) * dy + (z - start[2]) * dz) / (dx * dx + dy * dy + dz * dz);
    if (clampToEnds) t = Math.max(0, Math.min(1, t));
    return { t, distSqr: (x - start[0] - t * dx) ** 2 + (y - start[1] - t * dy) ** 2 + (z - start[2] - t * dz) ** 2 };
};

const capsule = (start: Vec3, end: Vec3, radius: number): Shape => ({
    ...around([start, end], radius),
    contains: (x, y, z) => segment(start, end, x, y, z, true).distSqr <= radius * radius,
    rasterize: (heightfield, ctx) => rasterizeCapsule(heightfield, start, end, radius, 1, 1, ctx),
});

const cylinder = (start: Vec3, end: Vec3, radius: number): Shape => ({
    ...around([start, end], radius),
    contains: (x, y, z) => {
        const { t, distSqr } = segment(start, end, x, y, z, false);
        return t >= 0 && t <= 1 && distSqr <= radius * radius;
    },
    rasterize: (heightfield, ctx) => rasterizeCylinder(heightfield, start, end, radius, 1, 1, ctx),
});

// every shape starts past the middle of a cell on x and z, so rounding its first cell up would drop a row and a column
const shapes: Record<string, Shape> = {
    sphere: {
        ...around([[5.2, 5, 5.2]], 1),
        contains: (x, y, z) => (x - 5.2) ** 2 + (y - 5) ** 2 + (z - 5.2) ** 2 <= 1,
        rasterize: (heightfield, ctx) => rasterizeSphere(heightfield, [5.2, 5, 5.2], 1, 1, 1, ctx),
    },
    box: {
        ...around([[5.2, 5, 5.2]], 1),
        contains: (x, y, z) => Math.max(Math.abs(x - 5.2), Math.abs(y - 5), Math.abs(z - 5.2)) <= 1,
        rasterize: (heightfield, ctx) =>
            rasterizeBox(
                heightfield,
                [5.2, 5, 5.2],
                [
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1],
                ],
                1,
                1,
                ctx,
            ),
    },
    'convex tetrahedron': {
        min: [4.2, 4, 4.2],
        max: [6.2, 6, 6.2],
        contains: (x, y, z) => x >= 4.2 && y >= 4 && z >= 4.2 && x - 4.2 + (y - 4) + (z - 4.2) <= 2,
        rasterize: (heightfield, ctx) =>
            rasterizeConvex(
                heightfield,
                [4.2, 4, 4.2, 6.2, 4, 4.2, 4.2, 6, 4.2, 4.2, 4, 6.2],
                [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
                1,
                1,
                ctx,
            ),
    },
    'upright capsule': capsule([5.2, 4, 5.2], [5.2, 6, 5.2], 1),
    'sloped capsule': capsule([1.8, 2, 5.3], [8.8, 8, 5.3], 0.6),
    'sloped diagonal capsule': capsule([1.8, 2, 1.8], [8.7, 8, 8.2], 0.6),
    'upright cylinder': cylinder([5.2, 4, 5.2], [5.2, 6, 5.2], 1),
    'sloped cylinder': cylinder([1.8, 2, 5.3], [8.8, 8, 5.3], 0.6),
    'sloped diagonal cylinder': cylinder([1.8, 2, 1.8], [8.7, 8, 8.2], 0.6),
};

describe('shape rasterization covers the whole shape', () => {
    for (const name in shapes) {
        test(name, () => {
            const { cells, missing, worst } = compareWithSamples(shapes[name]);
            expect(cells).toBeGreaterThan(20);
            expect(missing).toBe(0);
            // the capsule and cylinder tests are approximate, well within one cell height
            expect(worst).toBeLessThan(CELL_HEIGHT * 0.2);
        });
    }
});

test('parts of a shape below the heightfield do not add spans', () => {
    const heightfield = createHeightfield(SIZE, SIZE, [0, 0, 0, 10, 10, 10], CELL_SIZE, CELL_HEIGHT);
    // a slab tilted by 45 degrees, its top face is at y = x - 5
    const c = Math.SQRT1_2;
    const halfEdges: Vec3[] = [
        [3 * c, 3 * c, 0],
        [-0.2 * c, 0.2 * c, 0],
        [0, 0, 3],
    ];
    rasterizeBox(heightfield, [5 + 0.2 * c, -0.2 * c, 5], halfEdges, 1, 1, BuildContext.create());

    const hasSpan = (x: number) => heightfield.spans[x + 20 * SIZE] !== null;
    expect([15, 16, 17, 18].some(hasSpan)).toBe(false);
    expect([20, 21, 22, 23].every(hasSpan)).toBe(true);
});
