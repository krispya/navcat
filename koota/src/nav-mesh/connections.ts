// Off-mesh connections, and how they are attached to the nav mesh.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { nearestPoly } from '../query/closest';
import { DEFAULT_FILTER } from '../query/filter';
import { addLink, allocateConnectionNode, nodeRow, releaseNode, removeLinks, reserveNodes } from './nodes';
import { type NavMesh, navMeshOf } from './tables';
import { Attached, Attachment, Detached, OffMeshConnection, RowsInUse } from './traits';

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

/**
 * Adds an off-mesh connection. It is attached to the nav mesh when there are polygons near both ends, now or after adding tiles
 * later. Then it is in the state `Attached`.
 */
export function addOffMeshConnection(world: World, params: OffMeshConnectionParams): Entity {
    const rows = world.get(RowsInUse)!;
    const { start, end, radius, bidirectional, flags, area } = params;
    const sequence = rows.connectionSequence++;
    const connection = world.spawn(OffMeshConnection({ start, end, radius, bidirectional, flags, area, sequence }), Attachment);
    attach(navMeshOf(world), connection);
    return connection;
}

/** Changes an off-mesh connection. Returns whether it is attached to the nav mesh. */
export function updateOffMeshConnection(world: World, connection: Entity, params: OffMeshConnectionParams): boolean {
    if (!connection.has(Attachment)) return false;
    const { start, end, radius, bidirectional, flags, area } = params;
    detach(navMeshOf(world), connection);
    connection.set(OffMeshConnection, { start, end, radius, bidirectional, flags, area });
    return attach(navMeshOf(world), connection);
}

/** Removes an off-mesh connection. Returns whether there was one. */
export function removeOffMeshConnection(world: World, connection: Entity): boolean {
    if (!connection.has(Attachment)) return false;
    detach(navMeshOf(world), connection);
    connection.destroy();
    return true;
}

/** Attaches connections that lost one of their polygons, or got one, after the tiles changed. */
export function attachConnections(navMesh: NavMesh) {
    const { world } = navMesh;
    for (const connection of world.query(OffMeshConnection, Attachment).sortBy(OffMeshConnection, bySequence).toArray()) {
        const attached = connection.get(Attached);
        if (attached && nodeRow(navMesh, attached.startRef) !== -1 && nodeRow(navMesh, attached.endRef) !== -1) continue;
        detach(navMesh, connection);
        attach(navMesh, connection);
    }
}

const bySequence = ({ sequence }: Readonly<{ sequence: number }>) => sequence;

function attach(navMesh: NavMesh, connection: Entity): boolean {
    const { start, end, radius, bidirectional, flags, area } = connection.get(OffMeshConnection)!;
    const halfExtents = vec3.fromValues(radius, radius, radius);
    const position = vec3.create();
    const from = nearestPoly(navMesh, position, start as Vec3, halfExtents, DEFAULT_FILTER);
    const to = nearestPoly(navMesh, position, end as Vec3, halfExtents, DEFAULT_FILTER);
    if (from === -1 || to === -1) return false;

    reserveNodes(navMesh, navMesh.world.get(RowsInUse)!.nodes.count + 1);
    const node = allocateConnectionNode(navMesh, connection, area, flags);
    // The edge is 0 at the start of the connection, and 1 at the end.
    addLink(navMesh, from, node, 0, start as Vec3, start as Vec3, start as Vec3);
    addLink(navMesh, node, to, 1, end as Vec3, end as Vec3, end as Vec3);
    if (bidirectional) {
        addLink(navMesh, to, node, 1, end as Vec3, end as Vec3, end as Vec3);
        addLink(navMesh, node, from, 0, start as Vec3, start as Vec3, start as Vec3);
    }
    const { entity: refs } = navMesh.nodes;
    Attachment.enter(connection, Attached({ node: refs[node], startRef: refs[from], endRef: refs[to] }));
    return true;
}

function detach(navMesh: NavMesh, connection: Entity) {
    const attached = connection.get(Attached);
    if (!attached) return;
    for (const ref of [attached.startRef, attached.endRef]) {
        // One of the polygons can be gone already.
        const poly = nodeRow(navMesh, ref);
        if (poly !== -1) removeLinks(navMesh, poly, connection);
    }
    releaseNode(navMesh, nodeRow(navMesh, attached.node));
    Attachment.enter(connection, Detached);
}
