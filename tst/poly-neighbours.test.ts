import { expect, test } from 'vitest';
import { polygonsToNavMeshTilePolys } from '../src';

test('polys in large tiles are linked to their neighbours', () => {
    // more polys than fit in 15 bits
    const size = 190;
    const vertices: number[] = [];
    const polygons = [];
    for (let z = 0; z <= size; z++) {
        for (let x = 0; x <= size; x++) {
            vertices.push(x, 0, z);
        }
    }
    for (let z = 0; z < size; z++) {
        for (let x = 0; x < size; x++) {
            const v = x + z * (size + 1);
            polygons.push({ vertices: [v, v + size + 1, v + size + 2, v + 1], flags: 1, area: 1 });
        }
    }
    expect(polygons.length).toBeGreaterThan(0x8000);

    const { polys } = polygonsToNavMeshTilePolys(polygons, vertices, 0, [0, 0, 0, size, 1, size]);

    let wrong = 0;
    for (let z = 0; z < size; z++) {
        for (let x = 0; x < size; x++) {
            const i = x + z * size;
            // 1-based poly indices, or 0 for edges without a neighbour
            const expected = [x > 0 ? i : 0, z < size - 1 ? i + size + 1 : 0, x < size - 1 ? i + 2 : 0, z > 0 ? i - size + 1 : 0];
            if (polys[i].neis.some((nei, edge) => nei !== expected[edge])) wrong++;
        }
    }
    expect(wrong).toBe(0);
});
