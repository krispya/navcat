// What happens to a world that is used for more than one build, or has little in it.

import { createWorld, type World } from 'koota';
import type { Vec3 } from 'math';
import { expect, test } from 'vitest';
import {
    Attached,
    addOffMeshConnection,
    addTile,
    Complete,
    createNavMesh,
    createNearestPoly,
    createNodePath,
    createPath,
    createRaycastResult,
    createSurfaceMove,
    crowdActions,
    DEFAULT_FILTER,
    Failed,
    findNearestPoly,
    findPath,
    finishSlicedSearch,
    generateSoloNavMesh,
    generateTiledNavMesh,
    InProgress,
    isValid,
    Motion,
    moveAlongSurface,
    ObstacleAvoidance,
    OffNavMesh,
    POINT_OFF_MESH,
    raycast,
    removeTile,
    Separation,
    startSlicedSearch,
    TileGrid,
    takeSlicedSearch,
    updateCrowd,
    updateSlicedSearch,
    Walking,
} from '../src';
import { addSpan, createHeightfield, sortSpans } from '../src/generate/heightfield';
import { Cell, SolidSpan } from '../src/generate/traits';
import { navMeshOf } from '../src/nav-mesh/tables';
import { Face, Link, NodeRef, Point, TileBounds, Visit } from '../src/nav-mesh/traits';
import { ANY_FILTER } from '../src/query/filter';
import { makeLoops } from '../src/query/loops';
import { columnsOf, overTables, reserveRows, rowsOf } from '../src/shared/tables';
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
    generateSoloNavMesh(world, positions, indices, options);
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
    const world = createWorld();
    buildFloors(world, size, heights);
    const result = serialize(world);
    world.destroy();
    return result;
}

test('a build leaves nothing behind for the next one', () => {
    const world = createWorld();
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

test('a heightfield keeps its spans when its tables grow', () => {
    const world = createWorld();
    const size = 64;
    const layers = 70;
    createHeightfield(world, size, size, [0, 0, 0, size, layers * 2, size], 1, 1);
    for (let layer = 0; layer < layers; layer++) {
        for (let cell = 0; cell < size * size; cell++) addSpan(world, cell, layer * 2, layer * 2 + 1, 1 + (layer & 1), 1);
    }
    sortSpans(world);
    const { solid: cells } = columnsOf(world, Cell);
    const { min, max, area } = columnsOf(world, SolidSpan);
    expect(cells[size * size]).toBe(size * size * layers);
    for (const cell of [0, 1, size * size - 1]) {
        expect(cells[cell]).toBe(cell * layers);
        for (let layer = 0; layer < layers; layer++) {
            const span = cells[cell] + layer;
            expect([min[span], max[span], area[span]]).toEqual([layer * 2, layer * 2 + 1, 1 + (layer & 1)]);
        }
    }
    world.destroy();
});

test('searches fail when their nav mesh is replaced', () => {
    const world = createWorld();
    buildFloors(world, 14, [0]);
    const [start, end] = [createNearestPoly(), createNearestPoly()];
    findNearestPoly(start, world, [1, 0, 1], [1, 1, 1], ANY_FILTER);
    findNearestPoly(end, world, [13, 0, 13], [1, 1, 1], ANY_FILTER);
    const search = takeSlicedSearch(world);
    startSlicedSearch(world, search, start.ref, end.ref, start.position, end.position);
    expect(search.has(InProgress)).toBe(true);

    buildFloors(world, 14, [0]);
    expect(search.has(Failed)).toBe(true);
    expect(updateSlicedSearch(world, search, 100)).toBe(0);
    expect(search.has(Failed)).toBe(true);
    world.destroy();
});

test('a crowd can be empty, off the nav mesh, or lose the nav mesh', () => {
    const world = createWorld();
    buildFloors(world, 6, [0]);
    const { createCrowd, addAgent, requestMoveTarget } = crowdActions(world);
    createCrowd();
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

    const tile = removeTile(world, 0, 0, 0)!;
    expect(isValid(world, target.ref)).toBe(false);
    updateCrowd(world, 1 / 60);
    expect(agent.has(OffNavMesh)).toBe(true);
    addTile(world, tile);
    for (let i = 0; i < 5; i++) updateCrowd(world, 1 / 60);

    agent.destroy();
    far.destroy();
    updateCrowd(world, 1 / 60);
    world.destroy();
});

test('loops are made again when their columns or the loops they use are new', () => {
    const world = createWorld();
    reserveRows(world, 1, Point);
    reserveRows(world, 1, Face);
    const made = { inner: 0, outer: 0, other: 0 };
    const inner = overTables([Point], ({ position }) => {
        made.inner++;
        return { first: () => position[0] };
    });
    const outer = overTables([Face], ({ area }, world) => {
        made.outer++;
        const { first } = inner(world);
        return () => first() + area[0];
    });
    const other = overTables([Face], ({ area }) => {
        made.other++;
        return () => area[0];
    });
    /** Adds rows until the table has new columns. */
    const grow = (trait: typeof Point | typeof Face) => {
        const [field] = Object.keys(trait.schema);
        const before = (columnsOf(world, trait) as Record<string, unknown>)[field];
        while ((columnsOf(world, trait) as Record<string, unknown>)[field] === before) {
            reserveRows(world, rowsOf(world, trait) + 1, trait);
        }
    };

    const [first, firstOther] = [outer(world), other(world)];
    expect(outer(world)).toBe(first);
    expect(made).toEqual({ inner: 1, outer: 1, other: 1 });

    // The loops that use others follow them to their new columns.
    grow(Point);
    columnsOf(world, Point).position[0] = 5;
    columnsOf(world, Face).area[0] = 2;
    const second = outer(world);
    expect(second).not.toBe(first);
    expect(second()).toBe(7);
    expect(other(world)).toBe(firstOther);
    expect(outer(world)).toBe(second);
    expect(made).toEqual({ inner: 2, outer: 2, other: 1 });

    // Their own columns don't make the others new.
    const innerLoops = inner(world);
    grow(Face);
    columnsOf(world, Face).area[0] = 3;
    expect(outer(world)()).toBe(8);
    expect(inner(world)).toBe(innerLoops);
    expect(other(world)()).toBe(3);
    expect(made).toEqual({ inner: 2, outer: 3, other: 2 });

    // Each world has its own.
    const second_ = createWorld();
    reserveRows(second_, 1, Point);
    reserveRows(second_, 1, Face);
    expect(outer(second_)).not.toBe(outer(world));
    expect(made).toEqual({ inner: 3, outer: 4, other: 2 });
    world.destroy();
    second_.destroy();
});

/** Checks that the loops that the next query of a world uses are the ones for its columns as they are now. */
function expectCurrentLoops(world: World) {
    const { loops } = navMeshOf(world);
    if (loops === null) return;
    const current = makeLoops(world) as Record<string, unknown>;
    for (const [name, last] of Object.entries(loops)) expect(current[name], name).toBe(last);
}

test('queries see the tiles that are added after the tables have grown', () => {
    // A floor of 8 by 8 tiles.
    const size = 19;
    const source = createWorld();
    const positions = [0, 0, 0, 0, 0, size, size, 0, size, size, 0, 0];
    generateTiledNavMesh(source, positions, [0, 1, 2, 0, 2, 3], { ...options, tileSize: 16 });
    const tiles = getTileData(source);
    const { originX, originY, originZ, tileWidth, tileHeight } = source.get(TileGrid)!;
    const centerOf = ({ x, y }: { x: number; y: number }): Vec3 => [
        originX + (x + 0.5) * tileWidth,
        originY,
        originZ + (y + 0.5) * tileHeight,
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
    createNavMesh(world, [originX, originY, originZ], tileWidth, tileHeight);
    // This can only be attached when the first and the last tile are there. Until then every new tile looks for its ends.
    const connection = { start: first, end: last, radius: 0.3, bidirectional: true, flags: 1, area: 0 };
    const attached = addOffMeshConnection(world, connection);
    const tables = [NodeRef, Point, Link, Visit, TileBounds] as const;
    const arrays = () => tables.map((trait) => Object.values(columnsOf(world, trait))[0]);
    const growths = tables.map(() => 0);

    inside.forEach((tile, i) => {
        const center = centerOf(tile);
        expect(findNearestPoly(nearest, world, center, half, DEFAULT_FILTER)).toBe(false);
        expectCurrentLoops(world);
        const before = arrays();
        addTile(world, tile);
        arrays().forEach((array, table) => {
            if (array !== before[table]) growths[table]++;
        });
        expectCurrentLoops(world);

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
            const search = takeSlicedSearch(world);
            expectCurrentLoops(world);
            startSlicedSearch(world, search, start.ref, nearest.ref, start.position, nearest.position);
            while (search.has(InProgress)) updateSlicedSearch(world, search, 16);
            expect(search.has(Complete)).toBe(true);
            expect(finishSlicedSearch(nodes, world, search)).toBe(true);
            expect(nodes.complete).toBe(true);
        }
        expect(attached.has(Attached)).toBe(i === inside.length - 1);
        expectCurrentLoops(world);
    });
    // Every table got new columns several times while there were loops for the old ones.
    for (const count of growths) expect(count).toBeGreaterThanOrEqual(3);

    // With all tiles there, paths are the same as in the nav mesh that was made in one go.
    for (const tile of tiles) if (!inside.includes(tile)) addTile(world, tile);
    addOffMeshConnection(source, connection);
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
