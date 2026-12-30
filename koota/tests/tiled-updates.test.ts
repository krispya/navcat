import type { World } from 'koota';
import type { Box3 } from 'math/shapes';
import { expect, test } from 'vitest';
import { createWorld, generateActions, isValid, type TiledNavMeshOptions } from '../src';
import { nodesOf } from '../src/nav-mesh/tiles';
import { Links, NodeLinks, Nodes, TileSources, TilesInUse } from '../src/nav-mesh/traits';
import { getTileData } from './queries';

const options: TiledNavMeshOptions = {
    tileSize: 16,
    cellSize: 0.25,
    cellHeight: 0.15,
    walkableRadius: 0.25,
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

// Seven tiles, each made of eight strips. Leave a hole by omitting strips [first, end).
function floor(first = 0, end = 0) {
    const positions: number[] = [];
    const indices: number[] = [];
    for (let i = 0; i < 56; i++) {
        if (i >= first && i < end) continue;
        const x = i / 2;
        const v = positions.length / 3;
        positions.push(x, 0, 0, x, 0, 4, x + 0.5, 0, 4, x + 0.5, 0, 0);
        indices.push(v, v + 1, v + 2, v, v + 2, v + 3);
    }
    return { positions, indices };
}

function firstNode(world: World, x: number) {
    const tile = world.get(TileSources)!.columns.data.findIndex((data) => data?.x === x);
    return world.get(Nodes)!.columns.entity[nodesOf(world, tile)[0]];
}

// Compare the graph by tile and polygon. Rows and entity ids can differ after replacements.
function snapshot(world: World) {
    const sources = world.get(TileSources)!.columns;
    const nodeLinks = world.get(NodeLinks)!.columns;
    const links = world.get(Links)!.columns;
    const names = new Map<number, string>();
    for (let t = 0; t < world.get(TilesInUse)!.count; t++) {
        const tile = sources.data[t];
        if (!tile) continue;
        nodesOf(world, t).forEach((row, i) => {
            names.set(row, `${tile.x}/${tile.y}/${i}`);
        });
    }
    const edges: string[] = [];
    for (const [row, name] of names) {
        const first = nodeLinks.range[row * 2];
        const count = nodeLinks.range[row * 2 + 1];
        for (let i = first; i < first + count; i++) {
            edges.push(`${name}:${names.get(links.to[i])}:${links.edge[i]}`);
        }
    }
    return { tiles: getTileData(world).sort((a, b) => a.x - b.x), edges: edges.sort() };
}

test('local edits include the border, preserve distant polygons, and can empty and restore a tile', () => {
    const world = createWorld();
    const full = createWorld();
    const build = (geometry: ReturnType<typeof floor>, changed: Box3) => {
        const { positions, indices } = geometry;
        generateActions(world).generateTiledNavMesh(positions, indices, options, changed);
        generateActions(full).generateTiledNavMesh(positions, indices, options);
        expect(snapshot(world)).toEqual(snapshot(full));
    };
    const bounds: Box3 = [12, 0, 0, 16, 0, 4];
    build(floor(), bounds);
    const distant = firstNode(world, 0);
    const neighbour = firstNode(world, 2);
    build(floor(25, 26), [12.5, 0, 0, 13, 0, 4]);
    expect(isValid(world, neighbour)).toBe(false);
    for (let i = 0; i < 2; i++) {
        const removed = firstNode(world, 3);
        build(floor(24, 32), bounds);
        expect(isValid(world, removed)).toBe(false);
        expect(getTileData(world)).toHaveLength(6);
        build(floor(), bounds);
        expect(getTileData(world)).toHaveLength(7);
        expect(isValid(world, distant)).toBe(true);
    }
    world.destroy();
    full.destroy();
});

test('outside edits leave the grid alone, incompatible settings and bounds require a full rebuild', () => {
    const world = createWorld();
    const full = createWorld();
    const settings = { ...options };
    const build = ({ positions, indices }: ReturnType<typeof floor>) =>
        generateActions(world).generateTiledNavMesh(positions, indices, settings, [40, 0, 40, 41, 0, 41]);
    build(floor());
    const first = firstNode(world, 0);
    build(floor());
    expect(isValid(world, first)).toBe(true);
    settings.walkableRadius = 0.5;
    build(floor());
    expect(isValid(world, first)).toBe(false);
    const smaller = floor(0, 8);
    build(smaller);
    generateActions(full).generateTiledNavMesh(smaller.positions, smaller.indices, settings);
    expect(snapshot(world)).toEqual(snapshot(full));
    build(floor(0, 56));
    expect(getTileData(world)).toHaveLength(0);
    world.destroy();
    full.destroy();
});
