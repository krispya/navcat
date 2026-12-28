// The tiles of a nav mesh, and how they are connected.

import type { World } from 'koota';
import { vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { overTables, type RowsByEntity } from '../shared/tables';
import { BV, BV_INDEX } from './bv-tree';
import { attachConnections } from './connections';
import {
    addLink,
    allocateNodes,
    INTERNAL_LINK,
    NEI_EXTERNAL,
    NEI_WALL,
    releaseNode,
    removeLinks,
    reserveLinks,
    reserveNodes,
} from './nodes';
import { type NavMesh, navMeshOf, reserveNavMeshEntities, reserveTable } from './tables';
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
} from './tile';
import {
    BvNodes,
    Faces,
    FoundTiles,
    Neighbours,
    Openings,
    OutlineEdges,
    Points,
    RowsInUse,
    TILE_IN_USE,
    TileAt,
    TileBounds,
    TileHistory,
    TileKey,
    TileNodes,
    TilePosition,
    TileRows,
    TileSource,
} from './traits';

/** the last three bytes of `Links.edge` for a link that covers all of an edge inside a tile */
const INTERNAL_EDGE = INTERNAL_LINK << 8;

/** References have space for this in their sequence number. */
export const MAX_SEQUENCE = 2 ** 20 - 1;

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
    tileRow: RowsByEntity,
    found: Int32Array,
    order: Float64Array,
    x: number,
    y: number,
    count: number,
): number {
    const entities = world.lookupAll(TileAt(positionKey(x, y)));
    let end = count;
    for (let i = 0; i < entities.length; i++) {
        const tile = tileRow.get(entities[i])!;
        let place = end++;
        for (; place > count && order[found[place - 1]] > order[tile]; place--) found[place] = found[place - 1];
        found[place] = tile;
    }
    return end;
}

/** For adding and removing tiles. Queries use `tileLoops`. */
function tilesAt(navMesh: NavMesh, x: number, y: number): Int32Array {
    const { tile: found } = navMesh.found;
    return found.slice(0, findTiles(navMesh.world, navMesh.tileRow, found, navMesh.tilePositions.order, x, y, 0));
}

/**
 * Finding tiles for queries, as loops over the columns of a world.
 *
 * They are made for a world, because Koota looks up an identifier in tables that it reaches from the world: through a world that
 * is a constant, V8 reads them once per call, and through one that was passed in, it follows the same pointers again at every
 * step. A query like `queryPolygons` then spends a fifth of its time here.
 *
 * Adding a tile doesn't use these, because every time that it gives the tables new columns, the loops would be made again, and
 * only the first few sets of columns get loops of their own.
 */
export const tileLoops = overTables([FoundTiles, TilePosition], ({ tile: found }, { order }, world) => {
    /**
     * Finds the tiles at every position that a box touches in the xz plane, and puts them in `FoundTiles`. Returns how many.
     *
     * Takes the box and not its four numbers: V8 makes an object of every number that it passes to a function.
     */
    function collectTiles(bounds: Box3): number {
        const { grid, tileRow } = navMeshOf(world);
        const { originX, originZ, tileWidth, tileHeight } = grid;
        const left = Math.max(Math.floor((bounds[0] - originX) / tileWidth), grid.minX);
        const right = Math.min(Math.floor((bounds[3] - originX) / tileWidth), grid.maxX);
        const top = Math.max(Math.floor((bounds[2] - originZ) / tileHeight), grid.minY);
        const bottom = Math.min(Math.floor((bounds[5] - originZ) / tileHeight), grid.maxY);
        // Also stops for NaN.
        if (!(left <= right && top <= bottom)) return 0;
        let count = 0;
        for (let x = left | 0; x <= right; x++) {
            for (let y = top | 0; y <= bottom; y++) count = findTiles(world, tileRow, found, order, x, y, count);
        }
        return count;
    }

    return { collectTiles };
});

/** The index of a tile, or -1. */
function tileAt(navMesh: NavMesh, x: number, y: number, layer: number): number {
    const { layer: layers } = navMesh.tilePositions;
    return tilesAt(navMesh, x, y).find((tile) => layers[tile] === layer) ?? -1;
}

/** The nodes of the polygons of a tile. */
export function nodesOf(navMesh: NavMesh, tile: number): Int32Array {
    const { polys } = navMesh.tileRows;
    const first = polys[tile * 2];
    return navMesh.tileNodes.node.subarray(first, first + polys[tile * 2 + 1]);
}

// --- adding and removing tiles ---

/** `addTile` for the tables of a nav mesh. */
export function insertTile(navMesh: NavMesh, data: TileData): number {
    const { world, tilePositions, tileEntities } = navMesh;
    const { x, y, layer, polyCount } = data;
    deleteTile(navMesh, x, y, layer);

    const key = TileKey(`${x},${y},${layer}`);
    const history = world.lookup(key) ?? world.spawn(TileHistory, key);
    const sequence = (history.get(TileHistory)!.sequence + 1) % MAX_SEQUENCE;
    history.set(TileHistory, { sequence });

    const rows = world.get(RowsInUse)!;
    const tile = allocateTile(navMesh);
    const entity = tileEntities[tile];
    tilePositions.x[tile] = x;
    tilePositions.y[tile] = y;
    tilePositions.layer[tile] = layer;
    tilePositions.order[tile] = rows.tileOrder++;
    storeTile(navMesh, tile, data);
    reserveNodes(navMesh, rows.nodes + polyCount);
    reserveLinks(navMesh, data.neis.length + polyCount * 2);
    const nodes = nodesOf(navMesh, tile);
    allocateNodes(navMesh, entity, sequence, data.areas, data.flags, nodes);
    fillNodes(navMesh, tile);
    connectInside(navMesh, tile, nodes);

    // Connect with the other layers at the same position, then with the neighbours.
    for (const other of tilesAt(navMesh, x, y)) {
        const others = nodesOf(navMesh, other);
        connectTiles(navMesh, other, others, tile, nodes, -1);
        connectTiles(navMesh, tile, nodes, other, others, -1);
    }
    entity.add(TileAt(positionKey(x, y)));
    const { grid } = navMesh;
    grid.minX = Math.min(grid.minX, x);
    grid.minY = Math.min(grid.minY, y);
    grid.maxX = Math.max(grid.maxX, x);
    grid.maxY = Math.max(grid.maxY, y);
    for (let side = 0; side < 8; side += 2) {
        for (const other of tilesAt(navMesh, x + SIDE_X[side >> 1], y + SIDE_Y[side >> 1])) {
            const others = nodesOf(navMesh, other);
            connectTiles(navMesh, tile, nodes, other, others, side);
            connectTiles(navMesh, other, others, tile, nodes, (side + 4) & 7);
        }
    }

    attachConnections(navMesh);
    return tile;
}

/** `removeTile` for the tables of a nav mesh. */
export function deleteTile(navMesh: NavMesh, x: number, y: number, layer: number): TileData | null {
    const tile = tileAt(navMesh, x, y, layer);
    if (tile === -1) return null;
    const { tileRows, tileSources } = navMesh;
    const rows = navMesh.world.get(RowsInUse)!;
    const entity = navMesh.tileEntities[tile];
    entity.remove(TileAt);
    for (const other of tilesAt(navMesh, x, y)) disconnectTile(navMesh, other, tile);
    for (let side = 0; side < 4; side++) {
        for (const other of tilesAt(navMesh, x + SIDE_X[side], y + SIDE_Y[side])) disconnectTile(navMesh, other, tile);
    }

    const data = tileSources.data[tile];
    tileSources.data[tile] = null;
    for (const node of nodesOf(navMesh, tile)) releaseNode(navMesh, node);
    tileRows.polys[tile * 2 + 1] = 0;
    tileRows.nextUnused[tile] = rows.unusedTile;
    rows.unusedTile = tile + 1;

    attachConnections(navMesh);
    return data;
}

function allocateTile(navMesh: NavMesh): number {
    const rows = navMesh.world.get(RowsInUse)!;
    if (rows.unusedTile !== 0) {
        const tile = rows.unusedTile - 1;
        rows.unusedTile = navMesh.tileRows.nextUnused[tile];
        return tile;
    }
    reserveNavMeshEntities(navMesh, rows.tiles + 1, TilePosition, TileBounds, TileRows, TileSource);
    // For queries that touch all tiles.
    reserveTable(navMesh, FoundTiles, navMesh.tileEntities.length);
    return rows.tiles++;
}

/** Copies the geometry of a tile into the tables of the nav mesh. */
function storeTile(navMesh: NavMesh, tile: number, data: TileData) {
    const { world } = navMesh;
    const rows = world.get(RowsInUse)!;
    navMesh.tileSources.data[tile] = data;
    navMesh.tileRows.nextUnused[tile] = TILE_IN_USE;
    const isFull =
        rows.polys + data.polyCount > world.get(TileNodes)!.count ||
        rows.points + data.points.length / 3 > world.get(Points)!.count ||
        rows.faces + data.triangles.length / 4 > world.get(Faces)!.count ||
        rows.edges + data.edges.count > world.get(OutlineEdges)!.count ||
        rows.neighbours + data.neis.length > world.get(Neighbours)!.count ||
        rows.bvNodes + data.bvTree.length / BV > world.get(BvNodes)!.count;
    if (isFull) repack(navMesh);
    else appendTile(navMesh, tile, data);
}

/** Copies the geometry of all tiles again, to larger tables and leaving out removed tiles. */
function repack(navMesh: NavMesh) {
    const { world } = navMesh;
    const rows = world.get(RowsInUse)!;
    const sources = navMesh.tileSources.data.slice(0, rows.tiles);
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
    const slack = rows.points === 0 ? 1 : 2;
    const nodes = navMesh.tileNodes.node.slice();
    reserveTable(navMesh, TileNodes, polys * slack);
    reserveTable(navMesh, Points, points * slack);
    reserveTable(navMesh, Faces, faces * slack);
    reserveTable(navMesh, OutlineEdges, edges * slack);
    reserveTable(navMesh, Neighbours, neighbours * slack);
    reserveTable(navMesh, BvNodes, bvNodes * slack);
    rows.polys = 0;
    rows.points = 0;
    rows.faces = 0;
    rows.edges = 0;
    rows.neighbours = 0;
    rows.bvNodes = 0;
    const { polys: ranges } = navMesh.tileRows;
    for (let tile = 0; tile < sources.length; tile++) {
        const data = sources[tile];
        if (!data) continue;
        const [first, count] = [ranges[tile * 2], ranges[tile * 2 + 1]];
        appendTile(navMesh, tile, data);
        // The tile that is being added doesn't have nodes yet.
        if (count === 0) continue;
        nodesOf(navMesh, tile).set(nodes.subarray(first, first + count));
        fillNodes(navMesh, tile);
    }
}

function appendTile(navMesh: NavMesh, tile: number, data: TileData) {
    const { points, faces, edges, bvNodes, tileBounds, tileRows } = navMesh;
    const rows = navMesh.world.get(RowsInUse)!;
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

    rows.polys += data.polyCount;
    rows.points += data.points.length / 3;
    rows.faces += faceCount;
    rows.edges += edgeCount;
    rows.neighbours += data.neis.length;
    rows.bvNodes += bvCount;
}

/** Points the nodes of a tile to its geometry, and its neighbours and bounding volumes to its nodes. */
function fillNodes(navMesh: NavMesh, tile: number) {
    const nodes = nodesOf(navMesh, tile);
    const { polygons, details, neighbours, bvNodes, tileRows } = navMesh;
    const data = navMesh.tileSources.data[tile]!;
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
    const { bvNodes: ranges } = navMesh.tileBounds;
    for (let i = ranges[tile * 2], j = BV_INDEX; i < ranges[tile * 2 + 1]; i++, j += BV) {
        const index = data.bvTree[j];
        bvNodes.packed[i * BV + BV_INDEX] = index < 0 ? index : nodes[index];
    }
}

// --- connecting tiles ---

/** Only polygons on the side of a tile have links to other tiles. */
function disconnectTile(navMesh: NavMesh, from: number, to: number) {
    const { portals } = navMesh.tileSources.data[from]!;
    const nodes = nodesOf(navMesh, from);
    const entity = navMesh.tileEntities[to];
    for (let i = 0; i < portals.length; i += 3) removeLinks(navMesh, nodes[portals[i]], entity);
}

/** Connects the polygons inside a tile. */
function connectInside(navMesh: NavMesh, tile: number, nodes: Int32Array) {
    const { node: neighbours } = navMesh.neighbours;
    const { points, starts, polys, portals, polyCount } = navMesh.tileSources.data[tile]!;
    const firstNeighbour = navMesh.tileRows.neighbours[tile];
    // Every polygon gets space for a link across each edge inside the tile, and for two across each edge on its side.
    let total = (portals.length / 3) * 2;
    let most = 0;
    for (let poly = 0, portal = 0; poly < polyCount; poly++) {
        let capacity = 0;
        for (let nei = firstNeighbour + starts[poly]; nei < firstNeighbour + starts[poly + 1]; nei++)
            capacity += +(neighbours[nei] >= 0);
        total += capacity;
        for (; portal < portals.length && portals[portal] === poly; portal += 3) capacity += 2;
        most = Math.max(most, capacity);
    }
    reserveLinks(navMesh, total);
    // The openings of an edge have a wall on both sides.
    reserveTable(navMesh, Openings, most + 2);

    const rows = navMesh.world.get(RowsInUse)!;
    const { range, capacity: capacities } = navMesh.nodeLinks;
    const { to: ends, edge: edges, position, left, right } = navMesh.links;
    let link = rows.links;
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
    rows.links = link;
}

/** Adds links from one tile to another, across edges on `side`, or on any side for -1. */
function connectTiles(navMesh: NavMesh, from: number, fromNodes: Int32Array, to: number, toNodes: Int32Array, side: number) {
    const { data: sources } = navMesh.tileSources;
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
            addLink(navMesh, fromNodes[aPortals[i * 3]], toNodes[poly], edge, middle, left, right);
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
