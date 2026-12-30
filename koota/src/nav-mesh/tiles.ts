// The tiles of a nav mesh, and how they are connected.

import type { Entity, World } from 'koota';
import { vec2, vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { reserve } from '../shared/tables';
import { BV, BV_INDEX } from './bv-tree';
import {
    addLink,
    allocateNodes,
    INTERNAL_LINK,
    NEI_EXTERNAL,
    NEI_WALL,
    NO_REF,
    releaseNode,
    removeLinks,
    reserveLinks,
    reserveNodes,
} from './nodes';
import { releaseRow, takeRow } from './rows';
import {
    EXTERNAL_EDGE,
    POLY,
    POLY_CORNERS,
    POLY_EDGE_COUNT,
    POLY_EDGES,
    POLY_POINTS,
    POLY_TRIANGLE_COUNT,
    POLY_TRIANGLES,
    SLAB,
    type TileData,
} from './tile-data';
import {
    BvNodes,
    Details,
    Faces,
    FoundTiles,
    Links,
    Neighbours,
    NodeLinks,
    NodesInUse,
    OutlineEdges,
    Points,
    Polygons,
    RowsInUse,
    Tile,
    TileAt,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
    TilesInUse,
} from './traits';

/** the last three bytes of `Links.edge` for a link that covers all of an edge inside a tile */
const INTERNAL_EDGE = INTERNAL_LINK << 8;

const middle = vec3.create();
const left = vec3.create();
const right = vec3.create();
const edgeSize = vec3.create();

/** The steps to the neighbours of a tile: +x, +z, -x, -z. */
const SIDE_X = [1, 0, -1, 0];
const SIDE_Y = [0, 1, 0, -1];

// --- finding tiles ---

/** The key of a position for `TileAt`. */
function positionKey(x: number, y: number): number {
    return x * 2 ** 26 + y;
}

/**
 * Puts the tiles at a position in `found`, after the `count` that are there, in the order they were added.
 *
 * The build writes this into both of its callers, which have the tables in different places.
 */
/* @inline */ function findTiles(
    world: World,
    found: Int32Array,
    order: Float64Array,
    x: number,
    y: number,
    count: number,
): number {
    const entities = world.lookupAll(TileAt(positionKey(x, y)));
    let end = count;
    for (let i = 0; i < entities.length; i++) {
        const tile = entities[i].get(Tile)!.row;
        let place = end++;
        for (; place > count && order[found[place - 1]] > order[tile]; place--) found[place] = found[place - 1];
        found[place] = tile;
    }
    return end;
}

/** For adding and removing tiles. Queries use `collectTiles`. */
function tilesAt(world: World, x: number, y: number): Int32Array {
    const tilePositions = world.get(TilePositions)!.columns;
    const { tile: found } = world.get(FoundTiles)!.columns;
    return found.slice(0, findTiles(world, found, tilePositions.order, x, y, 0));
}

/**
 * Finds the tiles at every position that a box touches in the xz plane, and puts them in `FoundTiles`. Returns how many.
 *
 * Takes the box and not its four numbers: V8 makes an object of every number that it passes to a function.
 */
export function collectTiles(world: World, bounds: Box3): number {
    const { tile: found } = world.get(FoundTiles)!.columns;
    const { order } = world.get(TilePositions)!.columns;
    const { origin, tileWidth, tileHeight, min, max } = world.get(TileGrid)!;
    const left = Math.max(Math.floor((bounds[0] - origin[0]) / tileWidth), min[0]);
    const right = Math.min(Math.floor((bounds[3] - origin[0]) / tileWidth), max[0]);
    const top = Math.max(Math.floor((bounds[2] - origin[2]) / tileHeight), min[1]);
    const bottom = Math.min(Math.floor((bounds[5] - origin[2]) / tileHeight), max[1]);
    // Also stops for NaN.
    if (!(left <= right && top <= bottom)) return 0;
    let count = 0;
    for (let x = left | 0; x <= right; x++) {
        for (let y = top | 0; y <= bottom; y++) count = findTiles(world, found, order, x, y, count);
    }
    return count;
}

/** The row of a tile, or -1. */
function tileAt(world: World, x: number, y: number, layer: number): number {
    const { layer: layers } = world.get(TilePositions)!.columns;
    return tilesAt(world, x, y).find((tile) => layers[tile] === layer) ?? -1;
}

/** The rows of the nodes of the polygons of a tile. */
export function nodesOf(world: World, tile: number): Int32Array {
    const tileNodes = world.get(TileNodes)!.columns;
    const { polys } = world.get(TileRows)!.columns;
    const first = polys[tile * 2];
    return tileNodes.node.subarray(first, first + polys[tile * 2 + 1]);
}

// --- adding and removing tiles ---

/** Adds a tile, and connects it to its neighbours. There can't be one at the same position and layer. */
export function insertTile(world: World, data: TileData) {
    const tiles = world.get(Tiles)!.columns;
    const tilePositions = world.get(TilePositions)!.columns;
    const { x, y, layer, polyCount } = data;
    const tilesInUse = world.get(TilesInUse)!;
    if (tilesInUse.unused === 0) reserveTiles(world, tilesInUse.count + 1);
    const tile = takeRow(world, TilesInUse, tiles.nextUnused);
    tilePositions.x[tile] = x;
    tilePositions.y[tile] = y;
    tilePositions.layer[tile] = layer;
    const { tileOrder } = world.get(RowsInUse)!;
    tilePositions.order[tile] = tileOrder;
    world.set(RowsInUse, { tileOrder: tileOrder + 1 });
    const entity = world.spawn(Tile({ row: tile }));
    tiles.entity[tile] = entity;
    storeTile(world, tile, data);
    reserveNodes(world, world.get(NodesInUse)!.count + polyCount);
    reserveLinks(world, data.neis.length + polyCount * 2);
    const nodes = nodesOf(world, tile);
    allocateNodes(world, entity, data.areas, data.flags, nodes);
    fillNodes(world, tile);
    connectInside(world, tile, nodes);

    // Connect with the other layers at the same position, then with the neighbours.
    for (const other of tilesAt(world, x, y)) {
        const others = nodesOf(world, other);
        connectTiles(world, other, others, tile, nodes, -1);
        connectTiles(world, tile, nodes, other, others, -1);
    }
    entity.add(TileAt(positionKey(x, y)));
    const { min, max } = world.get(TileGrid)!;
    world.set(TileGrid, { min: vec2.min(min, min, [x, y]), max: vec2.max(max, max, [x, y]) });
    for (let side = 0; side < 8; side += 2) {
        for (const other of tilesAt(world, x + SIDE_X[side >> 1], y + SIDE_Y[side >> 1])) {
            const others = nodesOf(world, other);
            connectTiles(world, tile, nodes, other, others, side);
            connectTiles(world, other, others, tile, nodes, (side + 4) & 7);
        }
    }
}

/** Removes a tile. Returns what it was made from, or `null` when there is no tile. */
export function deleteTile(world: World, x: number, y: number, layer: number): TileData | null {
    const tile = tileAt(world, x, y, layer);
    if (tile === -1) return null;
    const tiles = world.get(Tiles)!.columns;
    const tileRows = world.get(TileRows)!.columns;
    const tileSources = world.get(TileSources)!.columns;
    const entity = tiles.entity[tile] as Entity;
    entity.remove(TileAt);
    for (const other of tilesAt(world, x, y)) disconnectTile(world, other, tile);
    for (let side = 0; side < 4; side++) {
        for (const other of tilesAt(world, x + SIDE_X[side], y + SIDE_Y[side])) disconnectTile(world, other, tile);
    }

    const data = tileSources.data[tile];
    tileSources.data[tile] = null;
    for (const node of nodesOf(world, tile)) releaseNode(world, node);
    tileRows.polys[tile * 2 + 1] = 0;
    entity.destroy();
    tiles.entity[tile] = NO_REF;
    releaseRow(world, TilesInUse, tiles.nextUnused, tile);
    return data;
}

/** Makes space for `count` tiles, and for queries that touch all of them. */
function reserveTiles(world: World, count: number) {
    for (const trait of [Tiles, TilePositions, TileBounds, TileRows, TileSources, FoundTiles]) reserve(world.get(trait)!, count);
}

/** Copies the geometry of a tile into the tables of the nav mesh. */
function storeTile(world: World, tile: number, data: TileData) {
    const tileSources = world.get(TileSources)!.columns;
    const rows = world.get(RowsInUse)!;
    tileSources.data[tile] = data;
    const isFull =
        rows.polys + data.polyCount > world.get(TileNodes)!.count ||
        rows.points + data.points.length / 3 > world.get(Points)!.count ||
        rows.faces + data.triangles.length / 4 > world.get(Faces)!.count ||
        rows.edges + data.edges.count > world.get(OutlineEdges)!.count ||
        rows.neighbours + data.neis.length > world.get(Neighbours)!.count ||
        rows.bvNodes + data.bvTree.length / BV > world.get(BvNodes)!.count;
    if (isFull) repack(world);
    else appendTile(world, tile, data);
}

/** Copies the geometry of all tiles again, to larger tables and leaving out removed tiles. */
function repack(world: World) {
    const sources = world.get(TileSources)!.columns.data.slice(0, world.get(TilesInUse)!.count);
    let polys = 0;
    let points = 0;
    let faces = 0;
    let edges = 0;
    let neighbours = 0;
    let bvNodes = 0;
    for (const data of sources) {
        if (!data) continue;
        polys += data.polyCount;
        points += data.points.length / 3;
        faces += data.triangles.length / 4;
        edges += data.edges.count;
        neighbours += data.neis.length;
        bvNodes += data.bvTree.length / BV;
    }
    // The first tile often is the only one.
    const slack = world.get(RowsInUse)!.points === 0 ? 1 : 2;
    const nodes = world.get(TileNodes)!.columns.node.slice();
    reserve(world.get(TileNodes)!, polys * slack);
    reserve(world.get(Points)!, points * slack);
    reserve(world.get(Faces)!, faces * slack);
    reserve(world.get(OutlineEdges)!, edges * slack);
    reserve(world.get(Neighbours)!, neighbours * slack);
    reserve(world.get(BvNodes)!, bvNodes * slack);
    world.set(RowsInUse, { polys: 0, points: 0, faces: 0, edges: 0, neighbours: 0, bvNodes: 0 });
    const { polys: ranges } = world.get(TileRows)!.columns;
    for (let tile = 0; tile < sources.length; tile++) {
        const data = sources[tile];
        if (!data) continue;
        const [first, count] = [ranges[tile * 2], ranges[tile * 2 + 1]];
        appendTile(world, tile, data);
        // The tile that is being added doesn't have nodes yet.
        if (count === 0) continue;
        nodesOf(world, tile).set(nodes.subarray(first, first + count));
        fillNodes(world, tile);
    }
}

function appendTile(world: World, tile: number, data: TileData) {
    const points = world.get(Points)!.columns;
    const faces = world.get(Faces)!.columns;
    const edges = world.get(OutlineEdges)!.columns;
    const bvNodes = world.get(BvNodes)!.columns;
    const tileBounds = world.get(TileBounds)!.columns;
    const tileRows = world.get(TileRows)!.columns;
    const rows = world.get(RowsInUse)!;
    tileRows.polys[tile * 2] = rows.polys;
    tileRows.polys[tile * 2 + 1] = data.polyCount;
    tileRows.points[tile] = rows.points;
    tileRows.faces[tile] = rows.faces;
    tileRows.edges[tile] = rows.edges;
    tileRows.neighbours[tile] = rows.neighbours;
    points.position.set(data.points, rows.points * 3);
    faces.points.set(data.triangles, rows.faces * 4);
    faces.corner.set(data.faces.corner, rows.faces * 3);
    faces.toSecond.set(data.faces.toSecond, rows.faces * 3);
    faces.toThird.set(data.faces.toThird, rows.faces * 3);
    faces.area.set(data.faces.area, rows.faces);
    const faceCount = data.triangles.length / 4;
    const edgeCount = data.edges.count;
    edges.start.set(data.edges.start, rows.edges * 3);
    edges.way.set(data.edges.way, rows.edges * 3);
    edges.lengthSqr.set(data.edges.lengthSqr, rows.edges);

    for (let i = 0; i < 6; i++) tileBounds.bounds[tile * 6 + i] = data.bounds[i];
    tileBounds.quantFactor[tile] = data.quantFactor;
    tileBounds.walkableClimb[tile] = data.walkableClimb;
    const bvCount = data.bvTree.length / BV;
    tileBounds.bvNodes[tile * 2] = rows.bvNodes;
    tileBounds.bvNodes[tile * 2 + 1] = rows.bvNodes + bvCount;
    bvNodes.packed.set(data.bvTree, rows.bvNodes * BV);

    world.set(RowsInUse, {
        polys: rows.polys + data.polyCount,
        points: rows.points + data.points.length / 3,
        faces: rows.faces + faceCount,
        edges: rows.edges + edgeCount,
        neighbours: rows.neighbours + data.neis.length,
        bvNodes: rows.bvNodes + bvCount,
    });
}

/** Points the nodes of a tile to its geometry, and its neighbours and bounding volumes to its nodes. */
function fillNodes(world: World, tile: number) {
    const nodes = nodesOf(world, tile);
    const polygons = world.get(Polygons)!.columns;
    const details = world.get(Details)!.columns;
    const neighbours = world.get(Neighbours)!.columns;
    const bvNodes = world.get(BvNodes)!.columns;
    const tileRows = world.get(TileRows)!.columns;
    const data = world.get(TileSources)!.columns.data[tile]!;
    const firstPoint = tileRows.points[tile];
    const firstFace = tileRows.faces[tile];
    const firstEdge = tileRows.edges[tile];
    const firstNeighbour = tileRows.neighbours[tile];
    for (let poly = 0; poly < data.polyCount; poly++) {
        const node = nodes[poly];
        const at = poly * POLY;
        polygons.corners[node * 2] = firstPoint + data.polys[at + POLY_POINTS] / 3;
        polygons.corners[node * 2 + 1] = data.polys[at + POLY_CORNERS];
        polygons.neighbours[node] = firstNeighbour + data.starts[poly];
        polygons.surface[node] = data.surfaces[poly];
        const face = firstFace + data.polys[at + POLY_TRIANGLES];
        details.faces[node * 2] = face;
        details.faces[node * 2 + 1] = face + data.polys[at + POLY_TRIANGLE_COUNT];
        const edge = firstEdge + data.polys[at + POLY_EDGES];
        details.edges[node * 2] = edge;
        details.edges[node * 2 + 1] = edge + data.polys[at + POLY_EDGE_COUNT];
    }
    for (let i = 0; i < data.neis.length; i++) {
        const nei = data.neis[i];
        const isInternal = nei !== 0 && nei <= data.polyCount;
        const across = nei & EXTERNAL_EDGE ? NEI_EXTERNAL : NEI_WALL;
        neighbours.node[firstNeighbour + i] = isInternal ? nodes[nei - 1] : across;
    }
    const { bvNodes: ranges } = world.get(TileBounds)!.columns;
    for (let i = ranges[tile * 2], j = BV_INDEX; i < ranges[tile * 2 + 1]; i++, j += BV) {
        const index = data.bvTree[j];
        bvNodes.packed[i * BV + BV_INDEX] = index < 0 ? index : nodes[index];
    }
}

// --- connecting tiles ---

/** Only polygons on the side of a tile have links to other tiles. */
function disconnectTile(world: World, from: number, to: number) {
    const { portals } = world.get(TileSources)!.columns.data[from]!;
    const nodes = nodesOf(world, from);
    const entity = world.get(Tiles)!.columns.entity[to] as Entity;
    for (let i = 0; i < portals.length; i += 3) removeLinks(world, nodes[portals[i]], entity);
}

/** Connects the polygons inside a tile. */
function connectInside(world: World, tile: number, nodes: Int32Array) {
    const { node: neighbours } = world.get(Neighbours)!.columns;
    const { points, starts, polys, portals, polyCount } = world.get(TileSources)!.columns.data[tile]!;
    const firstNeighbour = world.get(TileRows)!.columns.neighbours[tile];
    // Every polygon gets space for a link across each edge inside the tile, and for two across each edge on its side.
    let total = (portals.length / 3) * 2;
    for (let nei = firstNeighbour; nei < firstNeighbour + starts[polyCount]; nei++) total += +(neighbours[nei] >= 0);
    reserveLinks(world, total);

    const { range, capacity: capacities } = world.get(NodeLinks)!.columns;
    const { to: ends, edge: edges, position, left, right } = world.get(Links)!.columns;
    let link = world.get(RowsInUse)!.links;
    for (let poly = 0, portal = 0; poly < polyCount; poly++) {
        const from = nodes[poly];
        const corners = starts[poly + 1] - starts[poly];
        const nei = firstNeighbour + starts[poly];
        const first = polys[poly * POLY + POLY_POINTS];
        const firstLink = link;
        for (let edge = 0; edge < corners; edge++) {
            const to = neighbours[nei + edge];
            if (to < 0) continue;
            const a = first + edge * 3;
            const b = first + (edge + 1 === corners ? 0 : edge + 1) * 3;
            for (let axis = 0; axis < 3; axis++) {
                left[link * 3 + axis] = points[a + axis];
                right[link * 3 + axis] = points[b + axis];
                position[link * 3 + axis] = (points[a + axis] + points[b + axis]) * 0.5;
            }
            ends[link] = to;
            edges[link] = edge | INTERNAL_EDGE;
            link++;
        }
        const count = link - firstLink;
        for (; portal < portals.length && portals[portal] === poly; portal += 3) link += 2;
        range[from * 2] = firstLink;
        range[from * 2 + 1] = count;
        capacities[from] = link - firstLink;
    }
    world.set(RowsInUse, { links: link });
}

/** Adds links from one tile to another, across edges on `side`, or on any side for -1. */
function connectTiles(world: World, from: number, fromNodes: Int32Array, to: number, toNodes: Int32Array, side: number) {
    const { data: sources } = world.get(TileSources)!.columns;
    const { slabs: aSlabs, portals: aPortals } = sources[from]!;
    const { slabs: bSlabs, portals: bPortals, walkableClimb: climb } = sources[to]!;
    for (let i = 0; i * 3 < aPortals.length; i++) {
        const portalSide = aPortals[i * 3 + 2];
        if (side !== -1 && side !== portalSide) continue;
        const opposite = (portalSide + 4) & 7;
        const s = i * SLAB;
        const across = aSlabs[s + 6];
        const axis = portalSide % 4 === 0 ? 2 : 0;
        let connected = -1;
        for (let j = 0; j * 3 < bPortals.length; j++) {
            const poly = bPortals[j * 3];
            if (bPortals[j * 3 + 2] !== opposite || poly === connected) continue;
            const t = j * SLAB;
            if (Math.abs(across - bSlabs[t + 6]) > 0.01 || !slabsOverlap(aSlabs, s + 7, bSlabs, t + 7, climb)) continue;
            connected = poly;

            const start = aSlabs[s + axis];
            const size = aSlabs[s + 3 + axis] - start;
            const t0 = (Math.max(aSlabs[s + 7], bSlabs[t + 7]) - start) / size;
            const t1 = (Math.min(aSlabs[s + 9], bSlabs[t + 9]) - start) / size;
            const bmin = Math.round(Math.max(0, Math.min(1, Math.min(t0, t1))) * 255);
            const bmax = Math.round(Math.max(0, Math.min(1, Math.max(t0, t1))) * 255);
            const edge = aPortals[i * 3 + 1] | (portalSide << 8) | (bmin << 16) | (bmax << 24);
            vec3.fromBuffer(left, aSlabs, s);
            vec3.fromBuffer(right, aSlabs, s + 3);
            if (bmin !== 0 || bmax !== 255) {
                vec3.subtract(edgeSize, right, left);
                vec3.scaleAndAdd(right, left, edgeSize, bmax * (1 / 255));
                vec3.scaleAndAdd(left, left, edgeSize, bmin * (1 / 255));
            }
            vec3.scale(middle, vec3.add(middle, left, right), 0.5);
            addLink(world, fromNodes[aPortals[i * 3]], toNodes[poly], edge, middle, left, right);
        }
    }
}

/** Whether two edges overlap for more than 2 cm, at heights no more than twice `climb` apart. */
function slabsOverlap(a: Float64Array, s: number, b: Float64Array, t: number, climb: number): boolean {
    const pad = 0.01;
    const minX = Math.max(a[s] + pad, b[t] + pad);
    const maxX = Math.min(a[s + 2] - pad, b[t + 2] - pad);
    if (minX > maxX) return false;
    const aSlope = (a[s + 3] - a[s + 1]) / (a[s + 2] - a[s]);
    const aOffset = a[s + 1] - aSlope * a[s];
    const bSlope = (b[t + 3] - b[t + 1]) / (b[t + 2] - b[t]);
    const bOffset = b[t + 1] - bSlope * b[t];
    const dMin = bSlope * minX + bOffset - (aSlope * minX + aOffset);
    const dMax = bSlope * maxX + bOffset - (aSlope * maxX + aOffset);
    if (dMin * dMax < 0) return true;
    const threshold = climb * 2 * (climb * 2);
    return dMin * dMin <= threshold || dMax * dMax <= threshold;
}
