import { createActions, type Entity } from 'koota';
import type { Vec3 } from 'math';
import { attach, attachConnections, detach } from './connections';
import { nodeRow } from './nodes';
import type { TileData } from './tile';
import { deleteTile, insertTile } from './tiles';
import { Attachment, NavMesh, OffMeshConnection } from './traits';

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

/** What to do with the nav mesh of a world. It has one after `createNavMesh`. */
export const navMeshActions = createActions((world) => {
    /** Removes a tile. Returns what it was made from, or `null` when there is no tile. */
    function removeTile(x: number, y: number, layer: number): TileData | null {
        const navMesh = world.get(NavMesh)!;
        const data = deleteTile(navMesh, x, y, layer);
        if (data !== null) attachConnections(navMesh);
        return data;
    }

    return {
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
