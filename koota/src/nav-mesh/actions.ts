import { createActions, type Entity, record, type World } from 'koota';
import type { Vec3 } from 'math';
import { attach, attachConnections, detach } from './connections';
import { NO_REF, nodeRow } from './nodes';
import type { TileData } from './tile-data';
import { deleteTile, insertTile } from './tiles';
import {
    Areas,
    Attachment,
    Node,
    Nodes,
    NodesInUse,
    OffMeshConnection,
    RowsInUse,
    Tile,
    TileGrid,
    TileRows,
    TileSources,
    Tiles,
    TilesInUse,
} from './traits';

export type OffMeshConnectionParams = {
    start: Vec3;
    end: Vec3;
    /** how far the end points can be from the nav mesh */
    radius: number;
    /** whether agents can also go from the end to the start */
    bidirectional: boolean;
    flags: number;
    area: number;
};

/** What to do with the nav mesh of a world. It has no tiles, and no place for them, until `createNavMesh`. */
export const navMeshActions = createActions((world) => {
    /** Removes a tile. Returns what it was made from, or `null` when there is no tile. */
    function removeTile(x: number, y: number, layer: number): TileData | null {
        const data = deleteTile(world, x, y, layer);
        if (data !== null) attachConnections(world);
        return data;
    }

    return {
        /**
         * Starts an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tileWidth` along x and `tileHeight` along z.
         *
         * Replaces the last one of the world. Then references to its nodes can't be used any more, and searches on it fail.
         */
        createNavMesh(origin: Vec3, tileWidth: number, tileHeight: number) {
            clearNavMesh(world);
            const { revision } = world.get(TileGrid)!;
            // The record has the defaults, which are those of a grid without tiles.
            world.set(TileGrid, { ...record(TileGrid), origin, tileWidth, tileHeight, revision: revision + 1 });
        },

        removeTile,

        /** Adds a tile, and connects it to its neighbours. Replaces the tile at the same position and layer. */
        addTile(data: TileData) {
            removeTile(data.x, data.y, data.layer);
            insertTile(world, data);
            attachConnections(world);
        },

        /** Changes the flags of a node. Returns whether the node exists. */
        setFlags(ref: number, flags: number): boolean {
            const areas = world.get(Areas)!.columns;
            const row = nodeRow(world, ref);
            if (row === -1) return false;
            areas.flags[row] = flags;
            return true;
        },

        /** Changes the area of a node. Returns whether the node exists. */
        setArea(ref: number, area: number): boolean {
            const areas = world.get(Areas)!.columns;
            const row = nodeRow(world, ref);
            if (row === -1) return false;
            areas.area[row] = area;
            return true;
        },

        /**
         * Adds an off-mesh connection. It is attached to the nav mesh when there are polygons near both ends, now or after adding tiles
         * later. Then it is in the state `Attached`.
         */
        addOffMeshConnection({ start, end, radius, bidirectional, flags, area }: OffMeshConnectionParams): Entity {
            const { connectionSequence: sequence } = world.get(RowsInUse)!;
            world.set(RowsInUse, { connectionSequence: sequence + 1 });
            const connection = world.spawn(
                OffMeshConnection({ start, end, radius, bidirectional, flags, area, sequence }),
                Attachment,
            );
            attach(world, connection);
            return connection;
        },

        /** Changes an off-mesh connection. Returns whether it is attached to the nav mesh. */
        updateOffMeshConnection(connection: Entity, params: OffMeshConnectionParams): boolean {
            if (!connection.has(Attachment)) return false;
            const { start, end, radius, bidirectional, flags, area } = params;
            detach(world, connection);
            connection.set(OffMeshConnection, { start, end, radius, bidirectional, flags, area });
            return attach(world, connection);
        },

        /** Removes an off-mesh connection. Returns whether there was one. */
        removeOffMeshConnection(connection: Entity): boolean {
            if (!connection.has(Attachment)) return false;
            detach(world, connection);
            connection.destroy();
            return true;
        },
    };
});

/** Leaves the tables, but nothing in them that is still in use. */
function clearNavMesh(world: World) {
    const nodes = world.get(Nodes)!.columns;
    const tiles = world.get(Tiles)!.columns;
    const tileSources = world.get(TileSources)!.columns;
    const tileRows = world.get(TileRows)!.columns;
    world.query(Node).destroyAll();
    world.query(Tile).destroyAll();
    world.query(Attachment).destroyAll();
    nodes.entity.fill(NO_REF);
    tiles.entity.fill(NO_REF);
    tileSources.data.fill(null);
    tileRows.polys.fill(0);
    world.set(NodesInUse, record(NodesInUse));
    world.set(TilesInUse, record(TilesInUse));
    world.set(RowsInUse, record(RowsInUse));
}
