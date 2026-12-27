import { describe, expect, test } from 'vitest';
import {
    addHeightfieldSpan,
    BuildContext,
    buildCompactHeightfield,
    buildLayerRegions,
    buildRegionsMonotone,
    createHeightfield,
    WALKABLE_AREA,
} from '../src';

/** stacked floors of parallel walkways, one cell wide with one cell between them */
const buildWalkways = (size: number, floors: number) => {
    const heightfield = createHeightfield(size, size, [0, 0, 0, size, 100, size], 1, 1);
    for (let z = 0; z < size; z++) {
        for (let x = 0; x < size; x += 2) {
            for (let floor = 0; floor < floors; floor++) {
                addHeightfieldSpan(heightfield, x, z, floor * 20, floor * 20 + 2, WALKABLE_AREA, 1);
            }
        }
    }
    return buildCompactHeightfield(BuildContext.create(), 5, 1, heightfield);
};

describe('regions with more runs in a row than cells', () => {
    test('buildRegionsMonotone', () => {
        const compactHeightfield = buildWalkways(16, 4);
        expect(buildRegionsMonotone(BuildContext.create(), compactHeightfield, 0, 0, 0)).toBe(true);
        expect(new Set(compactHeightfield.spans.map((span) => span.region)).size).toBe(8 * 4);
    });

    test('buildLayerRegions', () => {
        const compactHeightfield = buildWalkways(16, 4);
        expect(buildLayerRegions(BuildContext.create(), compactHeightfield, 0, 0)).toBe(true);
        expect(new Set(compactHeightfield.spans.map((span) => span.region)).size).toBe(8 * 4);
    });
});
