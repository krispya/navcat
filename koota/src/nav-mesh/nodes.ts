// The nodes of a nav mesh, and the links between them.

import type { Entity } from 'koota';
import { type Vec3, vec3 } from 'math';
import { reserveSearches } from '../query/search';
import type { int } from '../shared/integers';
import { overTables } from '../shared/tables';
import { type NavMesh, reserveNavMeshEntities, reserveTable } from './tables';
import { Area, Detail, Links, NodeLinks, NodeRef, Openings, PartOf, Polygon, RowsInUse } from './traits';

/** Stands for no node. */
export const NO_REF = -1;

/** `Links.edge` has this as the side of a link inside a tile. */
export const INTERNAL_LINK = 0xff;

/** `Neighbours.node` for an edge without a neighbour in the tile. */
export const NEI_WALL = -1;
/** `Neighbours.node` for an edge that can have neighbours in other tiles. */
export const NEI_EXTERNAL = -2;

/** The index of a node, from its reference. */
export function nodeIndex(ref: number): number {
    return ref >>> 1;
}

/** Whether a reference is to a polygon, and not to an off-mesh connection. */
export function isPolyRef(ref: number): boolean {
    return (ref & 1) === 0;
}

/** Whether the reference is to a node that is still part of the nav mesh. */
export function hasNode(navMesh: NavMesh, ref: number): boolean {
    const { ref: refs } = navMesh.refs;
    const index = ref >>> 1;
    return index < refs.length && refs[index] === ref;
}

/** Looking up nodes and links for queries, as loops over the columns. The functions above and below are for changing the nav mesh. */
export const nodeLoops = overTables([NodeRef, NodeLinks, Links], ({ ref: refs }, { range: ranges }, { to: ends }) => {
    /** Whether the reference is to a node that is still part of the nav mesh. */
    function hasNode(ref: number): boolean {
        const index = ref >>> 1;
        return index < refs.length && refs[index] === ref;
    }

    /** The index of a polygon that is still part of the nav mesh, or -1. */
    function polyIndex(ref: number): number {
        return (ref & 1) === 0 && hasNode(ref) ? ref >>> 1 : -1;
    }

    /** The first link from one node to another, or -1. */
    function findLink(from: int, to: int): number {
        const first = ranges[from * 2];
        const end = first + ranges[from * 2 + 1];
        for (let link = first; link < end; link++) if (ends[link] === to) return link;
        return -1;
    }

    return { hasNode, polyIndex, findLink };
});

/** Makes space for `count` nodes, and for searches that visit all of them. */
export function reserveNodes(navMesh: NavMesh, count: number) {
    reserveNavMeshEntities(navMesh, count, NodeRef, Area, NodeLinks, Polygon, Detail);
    // A node can be visited from inside its tile, and once for each side of the tile.
    reserveSearches(navMesh, 1, count * 4);
}

/**
 * Adds a node to a tile, or for an off-mesh connection. Returns its index. There has to be space for it, see `reserveNodes`.
 */
export function allocateNode(
    navMesh: NavMesh,
    owner: Entity,
    kind: 0 | 1,
    sequence: number,
    area: number,
    flags: number,
): number {
    const { refs, areas, nodeLinks, polygons, details } = navMesh;
    const rows = navMesh.world.get(RowsInUse)!;
    let index = rows.unusedNode - 1;
    if (index !== -1) {
        rows.unusedNode = refs.nextUnused[index];
    } else {
        index = rows.nodes++;
    }
    refs.ref[index] = sequence * 2 ** 32 + index * 2 + kind;
    areas.area[index] = area;
    areas.flags[index] = flags;
    nodeLinks.capacity[index] = 0;
    for (let i = index * 2; i < index * 2 + 2; i++) {
        nodeLinks.range[i] = 0;
        // An off-mesh connection has no corners and no detail.
        polygons.corners[i] = 0;
        details.faces[i] = 0;
        details.edges[i] = 0;
    }
    navMesh.nodeEntities[index].add(PartOf(owner));
    return index;
}

/**
 * Adds a node for every polygon of a tile, and writes where they are to `nodes`. There has to be space for them, see
 * `reserveNodes`.
 */
export function allocateNodes(
    navMesh: NavMesh,
    owner: Entity,
    sequence: number,
    areas: Uint8Array,
    flags: Int32Array,
    nodes: Int32Array,
) {
    const { refs, areas: nodeAreas, nodeLinks, nodeEntities } = navMesh;
    const rows = navMesh.world.get(RowsInUse)!;
    const high = sequence * 2 ** 32;
    for (let poly = 0; poly < nodes.length; poly++) {
        let index = rows.unusedNode - 1;
        if (index !== -1) {
            rows.unusedNode = refs.nextUnused[index];
        } else {
            index = rows.nodes++;
        }
        refs.ref[index] = high + index * 2;
        nodeAreas.area[index] = areas[poly];
        nodeAreas.flags[index] = flags[poly];
        nodeLinks.capacity[index] = 0;
        nodeLinks.range[index * 2] = 0;
        nodeLinks.range[index * 2 + 1] = 0;
        nodeEntities[index].add(PartOf(owner));
        nodes[poly] = index;
    }
}

export function releaseNode(navMesh: NavMesh, index: number) {
    const rows = navMesh.world.get(RowsInUse)!;
    navMesh.refs.ref[index] = NO_REF;
    navMesh.nodeEntities[index].remove(PartOf('*'));
    navMesh.refs.nextUnused[index] = rows.unusedNode;
    navMesh.nodeLinks.range[index * 2 + 1] = 0;
    navMesh.nodeLinks.capacity[index] = 0;
    rows.unusedNode = index + 1;
}

/** Makes space for new links, by leaving out the ones that aren't used any more, and with more rows when that isn't enough. */
export function reserveLinks(navMesh: NavMesh, count: number) {
    const { world } = navMesh;
    const rows = world.get(RowsInUse)!;
    const end = rows.links;
    if (end + count <= world.get(Links)!.count) return;
    const { range, capacity } = navMesh.nodeLinks;
    let taken = 0;
    for (let node = 0; node < rows.nodes; node++) taken += capacity[node];
    // The links are copied to the rows after them first, because they aren't in the order of the nodes.
    reserveTable(navMesh, Links, Math.max((taken + count) * (end === 0 ? 1 : 2), end + taken));
    let to = end;
    for (let node = 0; node < rows.nodes; node++) {
        copyLinks(navMesh, to, range[node * 2], range[node * 2 + 1]);
        range[node * 2] = to - end;
        to += capacity[node];
    }
    copyLinks(navMesh, 0, end, to - end);
    rows.links = to - end;
}

/** Copies `count` links to other rows. */
function copyLinks({ links }: NavMesh, to: number, first: number, count: number) {
    if (count === 0) return;
    // Mostly this moves a few links, for which a loop is faster than `copyWithin`.
    const { to: nodes, edge, position, left, right } = links;
    for (let i = 0; i < count; i++) {
        nodes[to + i] = nodes[first + i];
        edge[to + i] = edge[first + i];
    }
    for (let i = 0; i < count * 3; i++) {
        position[to * 3 + i] = position[first * 3 + i];
        left[to * 3 + i] = left[first * 3 + i];
        right[to * 3 + i] = right[first * 3 + i];
    }
}

export function setLinkCapacity(navMesh: NavMesh, node: number, capacity: number) {
    reserveLinks(navMesh, capacity);
    // The openings of an edge have a wall on both sides.
    reserveTable(navMesh, Openings, capacity + 2);
    const { nodeLinks } = navMesh;
    const rows = navMesh.world.get(RowsInUse)!;
    copyLinks(navMesh, rows.links, nodeLinks.range[node * 2], nodeLinks.range[node * 2 + 1]);
    nodeLinks.range[node * 2] = rows.links;
    nodeLinks.capacity[node] = capacity;
    rows.links += capacity;
}

export function addLink(navMesh: NavMesh, from: number, to: number, edge: number, middle: Vec3, left: Vec3, right: Vec3) {
    const { links } = navMesh;
    const { range, capacity } = navMesh.nodeLinks;
    const count = range[from * 2 + 1];
    if (count === capacity[from]) setLinkCapacity(navMesh, from, count * 2 + 2);
    const link = range[from * 2] + count;
    range[from * 2 + 1] = count + 1;
    vec3.toBuffer(links.position, middle, link * 3);
    vec3.toBuffer(links.left, left, link * 3);
    vec3.toBuffer(links.right, right, link * 3);
    links.to[link] = to;
    links.edge[link] = edge;
}

/** Removes the links of a node that lead to a part of `owner`, which is a tile or an off-mesh connection. */
export function removeLinks(navMesh: NavMesh, from: number, owner: Entity) {
    const { links, nodeEntities } = navMesh;
    const { range } = navMesh.nodeLinks;
    const first = range[from * 2];
    const end = first + range[from * 2 + 1];
    let kept = first;
    for (let link = first; link < end; link++) {
        if (nodeEntities[links.to[link]].targetFor(PartOf) === owner) continue;
        if (kept !== link) copyLinks(navMesh, kept, link, 1);
        kept++;
    }
    range[from * 2 + 1] = kept - first;
}

/** Whether a link to another tile only covers a part of the edge. */
export function isPartial(packed: number): boolean {
    return ((packed >>> 8) & 0xff) !== INTERNAL_LINK && packed >>> 16 !== 0xff00;
}
