import type { World } from 'koota';
import type { Vec3 } from 'math';
import { makeLoops } from '../query/loops';
import { createRaycastResult } from '../query/raycast';
import { reserveSearches } from '../query/search';
import { createStraightPath } from '../query/straight-path';
import { createRefList } from '../shared/lists';
import { hasNode, NO_REF } from './nodes';
import { navMeshOf, openTables, reserveRows } from './tables';
import type { TileData } from './tile';
import { deleteTile, insertTile } from './tiles';
import {
    Area,
    Attachment,
    BvNode,
    Detail,
    emptyGrid,
    Face,
    Failed,
    FoundTile,
    InProgress,
    Link,
    Links,
    Neighbour,
    NodeRef,
    noRows,
    Opening,
    OpenVisit,
    OutlineEdge,
    PartOf,
    PathGoal,
    Point,
    Polygon,
    QueryScratch,
    RowsInUse,
    Search,
    SearchPool,
    SearchState,
    TileAt,
    TileBounds,
    TileGrid,
    TileHistory,
    TilePoly,
    TilePosition,
    TileRows,
    TileSource,
    Visit,
    VisitSlot,
} from './traits';

/**
 * Gives the world an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tileWidth` along x and `tileHeight` along z.
 *
 * Replaces the nav mesh that the world has. Then references to its nodes and searches on it can't be used any more.
 */
export function createNavMesh(world: World, origin: Vec3, tileWidth: number, tileHeight: number) {
    // A world that had a nav mesh keeps its tables, and what was looked up in them.
    if (world.has(TileGrid)) clearNavMesh(world);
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

    // Every table needs a row to have columns.
    for (const trait of [
        Link,
        Point,
        Face,
        OutlineEdge,
        Neighbour,
        BvNode,
        TilePoly,
        FoundTile,
        Opening,
        Visit,
        OpenVisit,
        VisitSlot,
    ]) {
        reserveRows(world, 1, trait);
    }
    reserveRows(world, 1, TilePosition, TileBounds, TileRows, TileSource);
    reserveRows(world, 1, Search, PathGoal);
    reserveRows(world, 1, NodeRef, Area, Links, Polygon, Detail);
    reserveSearches(openTables(world, makeLoops), 1, 4);
}

/** Leaves the tables, but nothing in them that is still in use. */
function clearNavMesh(world: World) {
    const navMesh = navMeshOf(world);
    navMesh.refs.ref.fill(NO_REF);
    world.query(NodeRef).remove(PartOf('*'));
    navMesh.tileSources.data.fill(null);
    navMesh.tileRows.polys.fill(0);
    world.query(TileAt).remove(TileAt);
    world.query(TileHistory).destroyAll();
    world.query(Attachment).destroyAll();
    for (const search of world.query(InProgress).toArray()) SearchState.enter(search, Failed);
    Object.assign(navMesh.grid, emptyGrid());
    Object.assign(world.get(RowsInUse)!, noRows());
}

/** Adds a tile, and connects it to its neighbours. Replaces the tile at the same position and layer. */
export function addTile(world: World, data: TileData) {
    insertTile(navMeshOf(world), data);
}

/** Removes a tile. Returns what it was made from, or `null` when there is no tile. */
export function removeTile(world: World, x: number, y: number, layer: number): TileData | null {
    return deleteTile(navMeshOf(world), x, y, layer);
}

/** Whether the reference is to a node that is still part of the nav mesh. */
export function isValid(world: World, ref: number): boolean {
    return hasNode(navMeshOf(world), ref);
}

/** The flags of a node, for query filters. */
export function getFlags(world: World, ref: number): number {
    return navMeshOf(world).areas.flags[ref >>> 1] >>> 0;
}

/** The area of a node, for query filters. */
export function getArea(world: World, ref: number): number {
    return navMeshOf(world).areas.area[ref >>> 1];
}

/** Changes the flags of a node. Returns whether the node exists. */
export function setFlags(world: World, ref: number, flags: number): boolean {
    if (!isValid(world, ref)) return false;
    navMeshOf(world).areas.flags[ref >>> 1] = flags;
    return true;
}

/** Changes the area of a node. Returns whether the node exists. */
export function setArea(world: World, ref: number, area: number): boolean {
    if (!isValid(world, ref)) return false;
    navMeshOf(world).areas.area[ref >>> 1] = area;
    return true;
}
