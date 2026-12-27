// Off-mesh connections, and how they are attached to the nav mesh.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { DEFAULT_FILTER } from '../query/filter';
import { addLink, allocateNode, hasNode, nodeIndex, releaseNode, removeLinks, reserveNodes } from './nodes';
import { loopsOf, type NavMesh, navMeshOf } from './tables';
import { MAX_SEQUENCE } from './tiles';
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
    const sequence = rows.connectionSequence;
    rows.connectionSequence = (sequence + 1) % MAX_SEQUENCE;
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
        if (attached && hasNode(navMesh, attached.startRef) && hasNode(navMesh, attached.endRef)) continue;
        detach(navMesh, connection);
        attach(navMesh, connection);
    }
}

const bySequence = ({ sequence }: Readonly<{ sequence: number }>) => sequence;

function attach(navMesh: NavMesh, connection: Entity): boolean {
    const { start, end, radius, bidirectional, flags, area, sequence } = connection.get(OffMeshConnection)!;
    const halfExtents = vec3.fromValues(radius, radius, radius);
    const position = vec3.create();
    const { nearestPoly } = loopsOf(navMesh).closest;
    const from = nearestPoly(position, start as Vec3, halfExtents, DEFAULT_FILTER);
    const to = nearestPoly(position, end as Vec3, halfExtents, DEFAULT_FILTER);
    if (from === -1 || to === -1) return false;

    reserveNodes(navMesh, navMesh.world.get(RowsInUse)!.nodes + 1);
    const node = allocateNode(navMesh, connection, 1, sequence, area, flags);
    // The edge is 0 at the start of the connection, and 1 at the end.
    addLink(navMesh, from, node, 0, start as Vec3, start as Vec3, start as Vec3);
    addLink(navMesh, node, to, 1, end as Vec3, end as Vec3, end as Vec3);
    if (bidirectional) {
        addLink(navMesh, to, node, 1, end as Vec3, end as Vec3, end as Vec3);
        addLink(navMesh, node, from, 0, start as Vec3, start as Vec3, start as Vec3);
    }
    const { ref: refs } = navMesh.refs;
    Attachment.enter(connection, Attached({ node, startRef: refs[from], endRef: refs[to] }));
    return true;
}

function detach(navMesh: NavMesh, connection: Entity) {
    const attached = connection.get(Attached);
    if (!attached) return;
    // One of the polygons can be gone already, and its index can be in use for another one.
    removeLinks(navMesh, nodeIndex(attached.startRef), connection);
    removeLinks(navMesh, nodeIndex(attached.endRef), connection);
    releaseNode(navMesh, attached.node);
    Attachment.enter(connection, Detached);
}
