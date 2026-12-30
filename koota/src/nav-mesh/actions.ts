import { createActions, type Entity, type World } from 'koota';
import type { Vec3 } from 'math';
import type { TileData } from '../tile-data/tile';
import { attach, attachConnections, detach } from './connections';
import { NO_REF, nodeRow } from './nodes';
import { deleteTile, insertTile } from './tiles';
import { Attachment, emptyGrid, NavMesh, Node, noRows, OffMeshConnection, Tile } from './traits';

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
        const navMesh = world.get(NavMesh)!;
        const data = deleteTile(navMesh, x, y, layer);
        if (data !== null) attachConnections(navMesh);
        return data;
    }

    return {
        /**
         * Starts an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tileWidth` along x and `tileHeight` along z.
         *
         * Replaces the last one of the world. Then references to its nodes can't be used any more, and searches on it fail.
         */
        createNavMesh(origin: Vec3, tileWidth: number, tileHeight: number) {
            const { grid } = clearNavMesh(world);
            Object.assign(grid, emptyGrid(), {
                originX: origin[0],
                originY: origin[1],
                originZ: origin[2],
                tileWidth,
                tileHeight,
                revision: grid.revision + 1,
            });
        },

        removeTile,

        /** Adds a tile, and connects it to its neighbours. Replaces the tile at the same position and layer. */
        addTile(data: TileData) {
            const navMesh = world.get(NavMesh)!;
            removeTile(data.x, data.y, data.layer);
            insertTile(navMesh, data);
            attachConnections(navMesh);
        },

        /** Changes the flags of a node. Returns whether the node exists. */
        setFlags(ref: number, flags: number): boolean {
            const navMesh = world.get(NavMesh)!;
            const row = nodeRow(navMesh, ref);
            if (row === -1) return false;
            navMesh.areas.flags[row] = flags;
            return true;
        },

        /** Changes the area of a node. Returns whether the node exists. */
        setArea(ref: number, area: number): boolean {
            const navMesh = world.get(NavMesh)!;
            const row = nodeRow(navMesh, ref);
            if (row === -1) return false;
            navMesh.areas.area[row] = area;
            return true;
        },

        /**
         * Adds an off-mesh connection. It is attached to the nav mesh when there are polygons near both ends, now or after adding tiles
         * later. Then it is in the state `Attached`.
         */
        addOffMeshConnection({ start, end, radius, bidirectional, flags, area }: OffMeshConnectionParams): Entity {
            const navMesh = world.get(NavMesh)!;
            const sequence = navMesh.rows.connectionSequence++;
            const connection = world.spawn(
                OffMeshConnection({ start, end, radius, bidirectional, flags, area, sequence }),
                Attachment,
            );
            attach(navMesh, connection);
            return connection;
        },

        /** Changes an off-mesh connection. Returns whether it is attached to the nav mesh. */
        updateOffMeshConnection(connection: Entity, params: OffMeshConnectionParams): boolean {
            if (!connection.has(Attachment)) return false;
            const { start, end, radius, bidirectional, flags, area } = params;
            const navMesh = world.get(NavMesh)!;
            detach(navMesh, connection);
            connection.set(OffMeshConnection, { start, end, radius, bidirectional, flags, area });
            return attach(navMesh, connection);
        },

        /** Removes an off-mesh connection. Returns whether there was one. */
        removeOffMeshConnection(connection: Entity): boolean {
            if (!connection.has(Attachment)) return false;
            detach(world.get(NavMesh)!, connection);
            connection.destroy();
            return true;
        },
    };
});

/** Leaves the tables, but nothing in them that is still in use. */
function clearNavMesh(world: World): NavMesh {
    const navMesh = world.get(NavMesh)!;
    world.query(Node).destroyAll();
    world.query(Tile).destroyAll();
    world.query(Attachment).destroyAll();
    navMesh.nodes.entity.fill(NO_REF);
    navMesh.tiles.entity.fill(NO_REF);
    navMesh.tileSources.data.fill(null);
    navMesh.tileRows.polys.fill(0);
    Object.assign(navMesh.rows, noRows());
    return navMesh;
}
