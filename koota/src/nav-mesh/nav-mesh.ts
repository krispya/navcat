import type { World } from 'koota';
import type { Vec3 } from 'math';
import { createRaycastResult } from '../query/raycast';
import { reserveSearches } from '../query/search';
import { createStraightPath } from '../query/straight-path';
import { createRefList } from '../shared/lists';
import { takeRow } from '../shared/rows';
import { NO_REF, nodeRow } from './nodes';
import type { TileData } from './tile';
import { deleteTile, insertTile } from './tiles';
import {
    Areas,
    Attachment,
    BvNodes,
    Details,
    emptyGrid,
    Faces,
    Failed,
    FoundTiles,
    InProgress,
    Links,
    NavMesh,
    Neighbours,
    Node,
    NodeLinks,
    Nodes,
    noRows,
    Openings,
    OpenVisits,
    OutlineEdges,
    openTables,
    Points,
    Polygons,
    QueryScratch,
    RowsInUse,
    Searches,
    SearchPool,
    SearchState,
    Tile,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
    VisitSlots,
    Visits,
} from './traits';

/**
 * Gives the world an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tileWidth` along x and `tileHeight` along z.
 *
 * Replaces the nav mesh that the world has. Then references to its nodes and searches on it can't be used any more.
 */
export function createNavMesh(world: World, origin: Vec3, tileWidth: number, tileHeight: number) {
    // A world that had a nav mesh keeps its tables, and what was looked up in them.
    if (world.has(NavMesh)) clearNavMesh(world);
    else addTables(world);
    Object.assign(world.get(TileGrid)!, {
        originX: origin[0],
        originY: origin[1],
        originZ: origin[2],
        tileWidth,
        tileHeight,
    });
}

function addTables(world: World) {
    world.add(TileGrid, RowsInUse, SearchPool);
    world.add(
        QueryScratch({
            ray: createRaycastResult(),
            corners: createStraightPath(),
            visited: createRefList(),
            corridor: createRefList(),
        }),
    );

    world.add(Links, Points, Faces, OutlineEdges, Neighbours, BvNodes, TileNodes);
    world.add(Nodes, Areas, NodeLinks, Polygons, Details);
    world.add(Tiles, TilePositions, TileBounds, TileRows, TileSources);
    world.add(FoundTiles, Openings, Searches, Visits, OpenVisits, VisitSlots);
    const navMesh = openTables(world);
    world.add(NavMesh(navMesh));
    reserveSearches(navMesh, 1, 4);
    // The first search is `MAIN_SEARCH`.
    takeRow(world.get(SearchPool)!.searches, navMesh.searches.nextUnused);
}

/** Leaves the tables, but nothing in them that is still in use. */
function clearNavMesh(world: World) {
    const navMesh = world.get(NavMesh)!;
    world.query(Node).destroyAll();
    world.query(Tile).destroyAll();
    navMesh.nodes.entity.fill(NO_REF);
    navMesh.tiles.entity.fill(NO_REF);
    navMesh.tileSources.data.fill(null);
    navMesh.tileRows.polys.fill(0);
    world.query(Attachment).destroyAll();
    for (const search of world.query(InProgress).toArray()) SearchState.enter(search, Failed);
    Object.assign(navMesh.grid, emptyGrid());
    Object.assign(world.get(RowsInUse)!, noRows());
}

/** Adds a tile, and connects it to its neighbours. Replaces the tile at the same position and layer. */
export function addTile(world: World, data: TileData) {
    insertTile(world.get(NavMesh)!, data);
}

/** Removes a tile. Returns what it was made from, or `null` when there is no tile. */
export function removeTile(world: World, x: number, y: number, layer: number): TileData | null {
    return deleteTile(world.get(NavMesh)!, x, y, layer);
}

/** Whether the reference is to a node that is still part of the nav mesh. */
export function isValid(world: World, ref: number): boolean {
    return nodeRow(world.get(NavMesh)!, ref) !== -1;
}

/** Whether a node is a polygon, and not an off-mesh connection. */
export function isPoly(world: World, ref: number): boolean {
    const navMesh = world.get(NavMesh)!;
    const row = nodeRow(navMesh, ref);
    return row !== -1 && navMesh.polygons.corners[row * 2 + 1] !== 0;
}

/** The flags of a node, for query filters. */
export function getFlags(world: World, ref: number): number {
    const navMesh = world.get(NavMesh)!;
    return navMesh.areas.flags[nodeRow(navMesh, ref)] >>> 0;
}

/** The area of a node, for query filters. */
export function getArea(world: World, ref: number): number {
    const navMesh = world.get(NavMesh)!;
    return navMesh.areas.area[nodeRow(navMesh, ref)];
}

/** Changes the flags of a node. Returns whether the node exists. */
export function setFlags(world: World, ref: number, flags: number): boolean {
    const navMesh = world.get(NavMesh)!;
    const row = nodeRow(navMesh, ref);
    if (row === -1) return false;
    navMesh.areas.flags[row] = flags;
    return true;
}

/** Changes the area of a node. Returns whether the node exists. */
export function setArea(world: World, ref: number, area: number): boolean {
    const navMesh = world.get(NavMesh)!;
    const row = nodeRow(navMesh, ref);
    if (row === -1) return false;
    navMesh.areas.area[row] = area;
    return true;
}
