// What happens to a world that is used for more than one build, or has little in it.

import { trait, type World } from 'koota';
import type { Vec3 } from 'math';
import { expect, test } from 'vitest';
import {
    Attached,
    Complete,
    createNearestPoly,
    createNodePath,
    createPath,
    createRaycastResult,
    createSurfaceMove,
    createWorld,
    crowdActions,
    DEFAULT_FILTER,
    erodeWalkableArea,
    Failed,
    findNearestPoly,
    findNodePath,
    findPath,
    generateActions,
    getFlags,
    InProgress,
    isValid,
    Motion,
    moveAlongSurface,
    navMeshActions,
    ObstacleAvoidance,
    OffNavMesh,
    POINT_OFF_MESH,
    prepareWorld,
    queryActions,
    raycast,
    Separation,
    TileGrid,
    updateCrowd,
    Walking,
} from '../src';
import { buildLogActions } from '../src/build-log/actions';
import { createCompactHeightfield } from '../src/compact-heightfield/data';
import { createHeightfield } from '../src/heightfield/data';
import { addSpan, rasterizeTriangles, resetHeightfield } from '../src/heightfield/rasterize';
import { sortSpans } from '../src/heightfield/steps';
import { ANY_FILTER } from '../src/nav-mesh/filter';
import { Links, Node, Nodes, Points, Tiles } from '../src/nav-mesh/traits';
import { Visits } from '../src/query/traits';
import { resize } from '../src/shared/rows';
import { nameNodes } from './names';
import { Sections } from './parity';
import { getTileData, recordNavMesh } from './queries';

const options = {
    cellSize: 0.15,
    cellHeight: 0.15,
    walkableRadius: 0.3,
    walkableClimb: 0.5,
    walkableHeight: 1.8,
    walkableSlopeAngle: 45,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 0.9,
    detailSampleMaxError: 0.15,
};

/** Builds a nav mesh for a square of `size` m at each of the heights. */
function buildFloors(world: World, size: number, heights: number[]) {
    const positions = heights.flatMap((y) => [0, y, 0, 0, y, size, size, y, size, size, y, 0]);
    const indices = heights.flatMap((_, i) => [0, 1, 2, 0, 2, 3].map((corner) => corner + i * 4));
    generateActions(world).generateSoloNavMesh(positions, indices, options);
}

function serialize(world: World) {
    const out = new Sections();
    recordNavMesh(out, 'nav-mesh', world);
    const tiles = JSON.stringify(getTileData(world), (_, value) =>
        ArrayBuffer.isView(value) ? Array.from(value as Uint8Array) : value,
    );
    return `${out.at('nav-mesh').join()} ${tiles}`;
}

function inNewWorld(size: number, heights: number[]) {
    const world = nameNodes(createWorld());
    buildFloors(world, size, heights);
    const result = serialize(world);
    world.destroy();
    return result;
}

test('a build leaves nothing behind for the next one', () => {
    const world = nameNodes(createWorld());
    const small = inNewWorld(6, [0]);
    const large = inNewWorld(14, [0, 3, 6]);
    expect(large).not.toBe(small);
    for (let i = 0; i < 3; i++) {
        buildFloors(world, 6, [0]);
        expect(serialize(world)).toBe(small);
        buildFloors(world, 14, [0, 3, 6]);
        expect(serialize(world)).toBe(large);
    }
    world.destroy();
});

test('resetting a world drops its nav mesh and the next build uses the new tables', () => {
    const world = createWorld();
    const nearest = createNearestPoly();
    buildFloors(world, 6, [0]);
    expect(findNearestPoly(nearest, world, [3, 0, 3], [1, 1, 1], ANY_FILTER)).toBe(true);

    world.reset();
    prepareWorld(world);
    buildFloors(world, 6, [8]);
    expect(findNearestPoly(nearest, world, [3, 0, 3], [1, 1, 1], ANY_FILTER)).toBe(false);
    expect(findNearestPoly(nearest, world, [3, 8, 3], [1, 1, 1], ANY_FILTER)).toBe(true);
    world.destroy();
});

test('a heightfield keeps its spans when its rows grow', () => {
    const heightfield = createHeightfield();
    const size = 64;
    const layers = 70;
    resetHeightfield(heightfield, size, size, [0, 0, 0, size, layers * 2, size], 1, 1);
    for (let layer = 0; layer < layers; layer++) {
        for (let cell = 0; cell < size * size; cell++) addSpan(heightfield, cell, layer * 2, layer * 2 + 1, 1 + (layer & 1), 1);
    }
    sortSpans(heightfield);
    const { solid: cells } = heightfield.cells.columns;
    const { min, max, area } = heightfield.solidSpans.columns;
    expect(cells[size * size]).toBe(size * size * layers);
    for (const cell of [0, 1, size * size - 1]) {
        expect(cells[cell]).toBe(cell * layers);
        for (let layer = 0; layer < layers; layer++) {
            const span = cells[cell] + layer;
            expect([min[span], max[span], area[span]]).toEqual([layer * 2, layer * 2 + 1, 1 + (layer & 1)]);
        }
    }
});

test('rasterization keeps every layer when the slots grow mid-batch', () => {
    const world = createWorld();
    const heightfield = createHeightfield();
    const layers = 80;
    resetHeightfield(heightfield, 1, 1, [0, 0, 0, 1, layers * 3, 1], 1, 1);
    const positions: number[] = [];
    for (let layer = layers - 1; layer >= 0; layer--) {
        const y = layer * 3;
        positions.push(0, y, 0, 0, y, 1, 1, y, 0);
    }
    const indices = Array.from({ length: layers * 3 }, (_, i) => i);
    rasterizeTriangles(buildLogActions(world), heightfield, positions, indices, new Uint8Array(layers).fill(1), 1);
    sortSpans(heightfield);

    expect(heightfield.cells.columns.solid[1]).toBe(layers);
    const { min, max } = heightfield.solidSpans.columns;
    for (let i = 0; i < layers; i++) expect([min[i], max[i]]).toEqual([i * 3, i * 3 + 1]);
    world.destroy();
});

test('erosion visits only the active spans when a build reuses larger scratch rows', () => {
    const compact = createCompactHeightfield();
    const { openSpans: spans, spanScratch: scratch } = compact;
    resize(scratch, 100);
    for (const count of [4, 100, 3]) {
        resize(spans, count);
        spans.columns.area.fill(1, 1, count);
        scratch.columns.value.fill(-1);
        erodeWalkableArea(compact, 1);

        // These isolated spans all touch a boundary. Row zero represents a missing neighbour.
        expect(spans.columns.area.slice(0, count)).toEqual(new Uint8Array(count));
        expect(scratch.columns.value[0]).toBe(0xffff);
        expect(scratch.columns.value.slice(1, count)).toEqual(new Float64Array(count - 1));
        if (count < scratch.count) expect(scratch.columns.value[count]).toBe(-1);
    }
});

test('searches fail when their nav mesh is replaced', () => {
    const world = createWorld();
    buildFloors(world, 14, [0]);
    const [start, end] = [createNearestPoly(), createNearestPoly()];
    findNearestPoly(start, world, [1, 0, 1], [1, 1, 1], ANY_FILTER);
    findNearestPoly(end, world, [13, 0, 13], [1, 1, 1], ANY_FILTER);
    const { takeSlicedSearch, startSlicedSearch, updateSlicedSearch } = queryActions(world);
    const search = takeSlicedSearch();
    startSlicedSearch(search, start.ref, end.ref, start.position, end.position);
    expect(search.has(InProgress)).toBe(true);

    buildFloors(world, 14, [0]);
    updateSlicedSearch(search, 100);
    expect(search.has(Failed)).toBe(true);
    world.destroy();
});

test('the first query on a nav mesh can be inside a walk', () => {
    const world = createWorld();
    const Walker = trait({ x: 1, reached: false });
    world.spawn(Walker);
    world.spawn(Walker({ x: 5 }));
    buildFloors(world, 6, [0]);
    const path = createPath();
    world.query(Walker).each((walker) => {
        const error = findPath(path, world, [walker.x, 0, 1], [3, 0, 5], [1, 1, 1], ANY_FILTER);
        walker.reached = error === null && path.complete;
    });
    expect(world.query(Walker).map((walker) => walker.get(Walker)!.reached)).toEqual([true, true]);
    world.destroy();
});

test('a reference is not valid for what replaces its node', () => {
    const world = createWorld();
    buildFloors(world, 14, [0]);
    const [before, after] = [createNearestPoly(), createNearestPoly()];
    const find = (out: typeof before) => findNearestPoly(out, world, [1, 0, 1], [1, 1, 1], ANY_FILTER);
    const rowOf = (ref: typeof before.ref) => ref.get(Node)!.row;

    const { addTile, removeTile, setFlags } = navMeshActions(world);
    // A tile that takes the place and the rows of another one, and then a whole nav mesh.
    const replacements = [() => addTile(removeTile(0, 0, 0)!), () => buildFloors(world, 14, [0])];
    for (const replace of replacements) {
        find(before);
        const row = rowOf(before.ref);
        setFlags(before.ref, 5);
        expect(getFlags(world, before.ref)).toBe(5);
        const nodes = world.query(Node).length;
        replace();
        find(after);
        expect(after.position).toEqual(before.position);
        expect(isValid(world, after.ref)).toBe(true);
        expect(world.query(Node).length).toBe(nodes);

        expect(row).toBeLessThan(nodes);
        expect(isValid(world, before.ref)).toBe(false);
        expect(setFlags(before.ref, 7)).toBe(false);
        expect(findNodePath(createNodePath(), world, before.ref, after.ref, after.position, after.position, ANY_FILTER)).toBe(
            false,
        );
    }
    world.destroy();
});

test('a crowd can be empty, off the nav mesh, or lose the nav mesh', () => {
    const world = createWorld();
    buildFloors(world, 6, [0]);
    const { addAgent, requestMoveTarget } = crowdActions(world);
    updateCrowd(world, 1 / 60);

    const addAgentWithAll = (position: Vec3) => {
        const agent = addAgent(position);
        agent.add(Separation, ObstacleAvoidance);
        return agent;
    };
    const far = addAgentWithAll([100, 0, 100]);
    expect(far.has(OffNavMesh)).toBe(true);
    updateCrowd(world, 1 / 60);
    expect(far.get(Motion)!.position).toEqual([100, 0, 100]);

    const agent = addAgentWithAll([1, 0, 1]);
    const target = createNearestPoly();
    findNearestPoly(target, world, [5, 0, 5], [1, 1, 1], ANY_FILTER);
    requestMoveTarget(agent, target.ref, target.position);
    for (let i = 0; i < 30; i++) updateCrowd(world, 1 / 60);
    expect(agent.has(Walking)).toBe(true);
    expect(agent.get(Motion)!.position[0]).toBeGreaterThan(1);

    const { addTile, removeTile } = navMeshActions(world);
    const tile = removeTile(0, 0, 0)!;
    expect(isValid(world, target.ref)).toBe(false);
    updateCrowd(world, 1 / 60);
    expect(agent.has(OffNavMesh)).toBe(true);
    addTile(tile);
    for (let i = 0; i < 5; i++) updateCrowd(world, 1 / 60);

    agent.destroy();
    far.destroy();
    updateCrowd(world, 1 / 60);
    world.destroy();
});

test('queries see the tiles that are added after the tables have grown', () => {
    // A floor of 8 by 8 tiles.
    const size = 19;
    const source = createWorld();
    const positions = [0, 0, 0, 0, 0, size, size, 0, size, size, 0, 0];
    generateActions(source).generateTiledNavMesh(positions, [0, 1, 2, 0, 2, 3], { ...options, tileSize: 16 });
    const tiles = getTileData(source);
    const { origin, tileWidth, tileHeight } = source.get(TileGrid)!;
    const centerOf = ({ x, y }: { x: number; y: number }): Vec3 => [
        origin[0] + (x + 0.5) * tileWidth,
        origin[1],
        origin[2] + (y + 0.5) * tileHeight,
    ];
    const half: Vec3 = [0.3, 1, 0.3];
    const [nearest, expected, start] = [createNearestPoly(), createNearestPoly(), createNearestPoly()];
    const [path, expectedPath] = [createPath(), createPath()];
    const [ray, move, nodes] = [createRaycastResult(), createSurfaceMove(), createNodePath()];
    // Only the tiles with floor at their center.
    const inside = tiles.filter((tile) => findNearestPoly(expected, source, centerOf(tile), half, DEFAULT_FILTER));
    expect(inside.length).toBeGreaterThanOrEqual(49);
    const [first, last] = [centerOf(inside[0]), centerOf(inside[inside.length - 1])];

    const world = createWorld();
    const { createNavMesh, addTile, addOffMeshConnection } = navMeshActions(world);
    const { takeSlicedSearch, startSlicedSearch, updateSlicedSearch, finishSlicedSearch } = queryActions(world);
    createNavMesh(origin, tileWidth, tileHeight);
    // This can only be attached when the first and the last tile are there. Until then every new tile looks for its ends.
    const connection = { start: first, end: last, radius: 0.3, bidirectional: true, flags: 1, area: 0 };
    const attached = addOffMeshConnection(connection);
    const tables = [Nodes, Points, Links, Visits, Tiles] as const;
    const arrays = () => tables.map((trait) => Object.values(world.get(trait)!.columns)[0]);
    const growths = tables.map(() => 0);
    let before = arrays();

    inside.forEach((tile, i) => {
        const center = centerOf(tile);
        expect(findNearestPoly(nearest, world, center, half, DEFAULT_FILTER)).toBe(false);
        addTile(tile);

        // The new tile is there, in the same place as in a nav mesh that was made in one go.
        expect(findNearestPoly(nearest, world, center, half, DEFAULT_FILTER)).toBe(true);
        expect(isValid(world, nearest.ref)).toBe(true);
        findNearestPoly(expected, source, center, half, DEFAULT_FILTER);
        expect(nearest.position).toEqual(expected.position);
        const near: Vec3 = [center[0] + 0.2, center[1], center[2] + 0.1];
        expect(raycast(ray, world, nearest.ref, nearest.position, near, DEFAULT_FILTER)).toBe(true);
        expect(moveAlongSurface(move, world, nearest.ref, nearest.position, near, DEFAULT_FILTER)).toBe(true);
        expect([move.position[0], move.position[2]]).toEqual([near[0], near[2]]);

        // Every tile is next to one that was added before, so there is a way from the first one.
        findNearestPoly(start, world, first, half, DEFAULT_FILTER);
        expect(findPath(path, world, first, center, half, DEFAULT_FILTER)).toBe(null);
        expect(path.complete).toBe(true);
        expect(path.nodes.refs[path.nodes.length - 1]).toBe(nearest.ref);

        // More searches give the tables of the searches more rows.
        if (i % 12 === 5) {
            const search = takeSlicedSearch();
            startSlicedSearch(search, start.ref, nearest.ref, start.position, nearest.position);
            while (search.has(InProgress)) updateSlicedSearch(search, 16);
            expect(search.has(Complete)).toBe(true);
            expect(finishSlicedSearch(nodes, search)).toBe(true);
            expect(nodes.complete).toBe(true);
        }
        expect(attached.has(Attached)).toBe(i === inside.length - 1);

        const after = arrays();
        after.forEach((array, table) => {
            if (array !== before[table]) growths[table]++;
        });
        before = after;
    });
    // The queries above exercised repeated growth of every table.
    for (const count of growths) expect(count).toBeGreaterThanOrEqual(3);

    // With all tiles there, paths are the same as in the nav mesh that was made in one go.
    for (const tile of tiles) if (!inside.includes(tile)) addTile(tile);
    navMeshActions(source).addOffMeshConnection(connection);
    for (const world_ of [world, source]) {
        const out = world_ === world ? path : expectedPath;
        expect(findPath(out, world_, first, last, half, DEFAULT_FILTER)).toBe(null);
        expect(out.complete).toBe(true);
    }
    const pointsOf = ({ points }: typeof path) => Array.from(points.positions.subarray(0, points.length * 3));
    expect(pointsOf(path)).toEqual(pointsOf(expectedPath));
    // The shortest way is the off-mesh connection.
    expect(path.points.flags.subarray(0, path.points.length)).toContain(POINT_OFF_MESH);
    for (const [from, to] of [
        [inside[3], inside[inside.length - 9]],
        [inside[inside.length - 2], inside[10]],
    ]) {
        expect(findPath(path, world, centerOf(from), centerOf(to), half, DEFAULT_FILTER)).toBe(null);
        expect(findPath(expectedPath, source, centerOf(from), centerOf(to), half, DEFAULT_FILTER)).toBe(null);
        expect(pointsOf(path)).toEqual(pointsOf(expectedPath));
        expect(path.points.length).toBeGreaterThan(1);
    }
    world.destroy();
    source.destroy();
});
