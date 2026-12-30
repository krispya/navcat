import type { World } from 'koota';
import type { Vec3 } from 'math';
import { NO_REF, nodeRow } from './nodes';
import {
    Areas,
    Attachment,
    BvNodes,
    Details,
    emptyGrid,
    Faces,
    FoundTiles,
    Links,
    NavMesh,
    Neighbours,
    Node,
    NodeLinks,
    Nodes,
    noRows,
    OutlineEdges,
    openTables,
    Points,
    Polygons,
    RowsInUse,
    Tile,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
} from './traits';

/** Gives the world an empty nav mesh, instead of the one that it has. See `createNavMesh`. */
export function resetNavMesh(world: World, origin: Vec3, tileWidth: number, tileHeight: number) {
    // A world that had a nav mesh keeps its tables, and what was looked up in them.
    if (world.has(NavMesh)) clearNavMesh(world);
    else addTables(world);
    const { grid } = world.get(NavMesh)!;
    Object.assign(grid, emptyGrid(), {
        originX: origin[0],
        originY: origin[1],
        originZ: origin[2],
        tileWidth,
        tileHeight,
        revision: grid.revision + 1,
    });
}

function addTables(world: World) {
    world.add(TileGrid, RowsInUse);
    world.add(Links, Points, Faces, OutlineEdges, Neighbours, BvNodes, TileNodes);
    world.add(Nodes, Areas, NodeLinks, Polygons, Details);
    world.add(Tiles, TilePositions, TileBounds, TileRows, TileSources, FoundTiles);
    world.add(NavMesh(openTables(world)));
}

/** Leaves the tables, but nothing in them that is still in use. */
function clearNavMesh(world: World) {
    const navMesh = world.get(NavMesh)!;
    world.query(Node).destroyAll();
    world.query(Tile).destroyAll();
    world.query(Attachment).destroyAll();
    navMesh.nodes.entity.fill(NO_REF);
    navMesh.tiles.entity.fill(NO_REF);
    navMesh.tileSources.data.fill(null);
    navMesh.tileRows.polys.fill(0);
    Object.assign(navMesh.rows, noRows());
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
