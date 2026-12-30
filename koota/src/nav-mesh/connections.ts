// Off-mesh connections, and how they are attached to the nav mesh.

import type { Entity, World } from 'koota';
import { vec3 } from 'math';
import { nearestPoly } from './closest';
import { DEFAULT_FILTER } from './filter';
import { addLink, allocateConnectionNode, nodeRow, releaseNode, removeLinks, reserveNodes } from './nodes';
import { Attached, Attachment, Detached, Nodes, NodesInUse, OffMeshConnection } from './traits';

/** Attaches connections that lost one of their polygons, or got one, after the tiles changed. */
export function attachConnections(world: World) {
    for (const connection of world.query(OffMeshConnection, Attachment).sortBy(OffMeshConnection, bySequence).toArray()) {
        const attached = connection.get(Attached);
        if (attached && nodeRow(world, attached.startRef) !== -1 && nodeRow(world, attached.endRef) !== -1) continue;
        detach(world, connection);
        attach(world, connection);
    }
}

const bySequence = ({ sequence }: Readonly<{ sequence: number }>) => sequence;

/** Adds the node of a connection when there are polygons near both ends. Returns whether there are. */
export function attach(world: World, connection: Entity): boolean {
    const { start, end, radius, bidirectional, flags, area } = connection.get(OffMeshConnection)!;
    const halfExtents = vec3.fromValues(radius, radius, radius);
    const position = vec3.create();
    const from = nearestPoly(world, position, start, halfExtents, DEFAULT_FILTER);
    const to = nearestPoly(world, position, end, halfExtents, DEFAULT_FILTER);
    if (from === -1 || to === -1) return false;

    reserveNodes(world, world.get(NodesInUse)!.count + 1);
    const node = allocateConnectionNode(world, connection, area, flags);
    // The edge is 0 at the start of the connection, and 1 at the end.
    addLink(world, from, node, 0, start, start, start);
    addLink(world, node, to, 1, end, end, end);
    if (bidirectional) {
        addLink(world, to, node, 1, end, end, end);
        addLink(world, node, from, 0, start, start, start);
    }
    const { entity: refs } = world.get(Nodes)!.columns;
    Attachment.enter(connection, Attached({ node: refs[node], startRef: refs[from], endRef: refs[to] }));
    return true;
}

/** Removes the node of a connection, if it has one. */
export function detach(world: World, connection: Entity) {
    const attached = connection.get(Attached);
    if (!attached) return;
    for (const ref of [attached.startRef, attached.endRef]) {
        // One of the polygons can be gone already.
        const poly = nodeRow(world, ref);
        if (poly !== -1) removeLinks(world, poly, connection);
    }
    releaseNode(world, nodeRow(world, attached.node));
    Attachment.enter(connection, Detached);
}
