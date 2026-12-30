// Runs the scenarios of rust/tests/parity/record.ts, and compares every intermediate result with the TypeScript library.

import { test } from 'vitest';
import { createBoxes, createRandom, loadNavTest } from '../../rust/tests/parity/scenes';
import { compactHeightfieldActions } from '../src/compact-heightfield/actions';
import { erodeAndMarkWalkableAreas, medianFilterWalkableArea } from '../src/compact-heightfield/systems';
import { generateActions } from '../src/generate/actions';
import type { NavMeshOptions } from '../src/generate/traits';
import { mergePositionsAndIndices } from '../src/input-mesh/merge-positions';
import { navMeshActions } from '../src/nav-mesh/actions';
import { createWorld } from '../src/world';
import { runCrowd, runObstacleAvoidance, runStackedCrowd } from './crowd';
import { addShapes, generate, type Options } from './generation';
import { nameNodes } from './names';
import { Sections } from './parity';
import { churn, getTileData, recordNavMesh, runQueries } from './queries';

function check(scenario: string, run: (out: Sections) => void) {
    const out = new Sections();
    run(out);
    out.check(scenario);
}

const navTest = loadNavTest();
const TESSELLATE_ALL = { wallEdges: true, areaEdges: true };

test.for([
    ['nav-test', { borderSize: 0, tileSize: 0 }, 1],
    ['nav-test-tiled', { borderSize: 4, tileSize: 32 }, 4],
] as const)('%s', ([name, options, seed]) => {
    const world = nameNodes(createWorld());
    check(name, (out) => {
        generate(out, world, navTest, options);
        runQueries(out, world, seed, 150);
        churn(out, world, seed + 1);
    });
    check(`${name}-off-mesh`, (out) => runQueries(out, world, seed + 2, 150));
});

test.for<[string, Partial<Options>]>([
    ['nav-test-monotone', { partition: 'monotone', maxVertices: 6, maxEdgeLength: 0, sampleDistance: 0 }],
    [
        'nav-test-layers',
        {
            partition: 'layers',
            borderSize: 3,
            radius: 0,
            maxVertices: 3,
            maxError: 0.5,
            tessellation: TESSELLATE_ALL,
            tileSize: 48,
        },
    ],
    [
        'nav-test-fine',
        { cellSize: 0.05, cellHeight: 0.05, radius: 3, climb: 8, height: 12, sampleDistance: 0.3, sampleMaxError: 0.05 },
    ],
])('%s', ([name, options]) => {
    check(name, (out) => generate(out, nameNodes(createWorld()), navTest, options));
});

test('nav-test-areas', () => {
    const edit: Options['edit'] = (world, b) => {
        const { markBoxArea, markCylinderArea, markConvexPolyArea, markRotatedBoxArea } = compactHeightfieldActions(world);
        const x = (b[0] + b[3]) / 2;
        const y = b[1];
        const z = (b[2] + b[5]) / 2;
        markBoxArea([x - 3, y, z - 4, x + 1, y + 2, z - 2], 2);
        markCylinderArea([x + 3, y, z + 2], 1.7, 3, 3);
        const polygon = [
            [x - 2, 0, z + 1],
            [x, 0, z + 4],
            [x + 2, 0, z + 1.5],
            [x + 0.5, 0, z - 0.5],
        ] as const;
        markConvexPolyArea(
            polygon.map((v) => [...v]),
            y,
            y + 4,
            4,
        );
        markRotatedBoxArea([x - 3, y + 1, z + 3], [1.5, 1, 0.5], 0, 5);
        const thresholds = [
            { area: 7, walkableRadiusVoxels: 5 },
            { area: 6, walkableRadiusVoxels: 3 },
        ];
        erodeAndMarkWalkableAreas(world, 1, thresholds);
        medianFilterWalkableArea(world);
    };
    check('nav-test-areas', (out) => {
        const world = nameNodes(createWorld());
        generate(out, world, navTest, { edit, tessellation: TESSELLATE_ALL });
        runQueries(out, world, 7, 60);
    });
});

test.for([1, 2, 3, 4, 5, 6])('boxes-%d', (seed) => {
    const rand = createRandom(seed + 100);
    const isOdd = seed % 2 === 1;
    const options: Partial<Options> = {
        partition: (['watershed', 'monotone', 'layers'] as const)[seed % 3],
        borderSize: isOdd ? 0 : 3,
        tileSize: isOdd ? 0 : 40,
        cellHeight: 0.1,
        height: 9,
        editSolid: (world) => addShapes(world, rand),
    };
    check(`boxes-${seed}`, (out) => {
        const world = nameNodes(createWorld());
        generate(out, world, createBoxes(seed, 15 * seed), options);
        runQueries(out, world, seed + 200, 60);
    });
});

const OPTIONS: NavMeshOptions = {
    cellSize: 0.15,
    cellHeight: 0.15,
    walkableRadius: 0.1,
    walkableClimb: 0.5,
    walkableHeight: 0.25,
    walkableSlopeAngle: 45,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 0.9,
    detailSampleMaxError: 0.15,
};
const TILED_OPTIONS = { ...OPTIONS, tileSize: 32 };

test('blocks', () => {
    check('blocks', (out) => {
        const scenes = { 'nav-test': navTest, boxes: createBoxes(9, 80) };
        const merged = mergePositionsAndIndices(Object.values(scenes));
        out.addAll('merged-positions', merged.positions);
        out.addAll('merged-indices', merged.indices);
        // What a build leaves in the world must not reach the next one.
        const world = nameNodes(createWorld());
        const { generateSoloNavMesh, generateTiledNavMesh } = generateActions(world);
        for (const [name, { positions, indices }] of Object.entries(scenes)) {
            generateSoloNavMesh(positions, indices, OPTIONS);
            recordNavMesh(out, `${name}/solo`, world);
            generateTiledNavMesh(positions, indices, TILED_OPTIONS);
            recordNavMesh(out, `${name}/tiled`, world);
        }
    });
});

test('obstacle-avoidance', () => check('obstacle-avoidance', (out) => runObstacleAvoidance(out, 14, 2000)));

test('crowd-stacked', () => {
    const world = nameNodes(createWorld());
    generateActions(world).generateSoloNavMesh(navTest.positions, navTest.indices, OPTIONS);
    check('crowd-stacked', (out) => runStackedCrowd(out, world));
});

test('crowd', () => {
    const world = nameNodes(createWorld());
    generateActions(world).generateSoloNavMesh(navTest.positions, navTest.indices, OPTIONS);
    check('crowd', (out) => {
        churn(out, world, 11);
        runCrowd(out, world, 12, 120, 600);
    });
});

test('crowd-changing-tiles', () => {
    const scene = createBoxes(9, 80);
    const world = nameNodes(createWorld());
    generateActions(world).generateTiledNavMesh(scene.positions, scene.indices, TILED_OPTIONS);
    const { addTile, removeTile } = navMeshActions(world);
    const removed = getTileData(world).filter((_, i) => i % 3 === 1);
    check('crowd-changing-tiles', (out) => {
        runCrowd(out, world, 13, 80, 400, (update) => {
            if (update === 150) for (const { x, y, layer } of removed) removeTile(x, y, layer);
            if (update === 250) for (const tile of removed) addTile(tile);
        });
    });
});
