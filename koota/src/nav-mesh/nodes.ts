// The nodes of a nav mesh, and the links between them.

import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import type { int } from '../shared/integers';
import { reserve } from '../shared/tables';
import { releaseRow, takeRow } from './rows';
import { Areas, Details, Links, NavMesh, Node, NodeLinks, Nodes, PartOf, Polygons } from './traits';

/** Stands for no node. An entity is never -1. */
export const NO_REF = -1 as Entity;

/** `Links.edge` has this as the side of a link inside a tile. */
export const INTERNAL_LINK = 0xff;

/** `Neighbours.node` for an edge without a neighbour in the tile. */
export const NEI_WALL = -1;
/** `Neighbours.node` for an edge that can have neighbours in other tiles. */
export const NEI_EXTERNAL = -2;

/** The row of a node, or -1 when it isn't part of the nav mesh any more. */
export function nodeRow(navMesh: NavMesh, ref: number): number {
    return rowIn(navMesh.world, ref);
}

/** Takes the `World` itself, so the plugin can call Koota directly. */
function rowIn(world: World, ref: number): number {
    return world.has(ref as Entity) ? ((ref as Entity).get(Node)?.row ?? -1) : -1;
}

/** The row of a polygon that is still part of the nav mesh, or -1. */
export function polyRow(navMesh: NavMesh, ref: number): number {
    const { corners } = navMesh.polygons;
    const row = nodeRow(navMesh, ref);
    // An off-mesh connection has no corners.
    return row !== -1 && corners[row * 2 + 1] !== 0 ? row : -1;
}

/** The first link from one node to another, or -1. */
export function findLink(navMesh: NavMesh, from: int, to: int): number {
    const { range: ranges } = navMesh.nodeLinks;
    const { to: ends } = navMesh.links;
    const first = ranges[from * 2];
    const end = first + ranges[from * 2 + 1];
    for (let link = first; link < end; link++) if (ends[link] === to) return link;
    return -1;
}

/**
 * The first link from a node to another one, which is given as an entity, or -1. Links only lead to nodes that are part of the nav mesh, so
 * this also says whether the other node still is, without looking up its row.
 */
export function findLinkTo(navMesh: NavMesh, from: int, ref: number): number {
    const { range: ranges } = navMesh.nodeLinks;
    const { to: ends } = navMesh.links;
    const { entity: refs } = navMesh.nodes;
    const first = ranges[from * 2];
    const end = first + ranges[from * 2 + 1];
    for (let link = first; link < end; link++) if (refs[ends[link]] === ref) return link;
    return -1;
}

/** Makes space for `count` nodes. */
export function reserveNodes(navMesh: NavMesh, count: number) {
    for (const trait of [Nodes, Areas, NodeLinks, Polygons, Details]) reserve(navMesh.world.get(trait)!, count);
}

/** Adds the node of an off-mesh connection. Returns its row. There has to be space for it, see `reserveNodes`. */
export function allocateConnectionNode(navMesh: NavMesh, connection: Entity, area: number, flags: number): number {
    const { world, rows, nodes, areas, nodeLinks, polygons, details } = navMesh;
    const index = takeRow(rows.nodes, nodes.nextUnused);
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
    nodes.entity[index] = world.spawn(Node({ row: index }), PartOf(connection));
    return index;
}

/**
 * Adds a node for every polygon of a tile, and writes their rows to `rows`. There has to be space for them, see `reserveNodes`.
 */
export function allocateNodes(navMesh: NavMesh, tile: Entity, areas: Uint8Array, flags: Int32Array, rows: Int32Array) {
    const { world, areas: nodeAreas, nodeLinks } = navMesh;
    const { entity: entities, nextUnused } = navMesh.nodes;
    const { nodes: use } = navMesh.rows;
    for (let poly = 0; poly < rows.length; poly++) {
        const index = takeRow(use, nextUnused);
        nodeAreas.area[index] = areas[poly];
        nodeAreas.flags[index] = flags[poly];
        nodeLinks.capacity[index] = 0;
        nodeLinks.range[index * 2] = 0;
        nodeLinks.range[index * 2 + 1] = 0;
        entities[index] = world.spawn(Node({ row: index }), PartOf(tile));
        rows[poly] = index;
    }
}

/** Destroys the node of a row. */
export function releaseNode(navMesh: NavMesh, row: number) {
    const { rows, nodes, nodeLinks } = navMesh;
    (nodes.entity[row] as Entity).destroy();
    nodes.entity[row] = NO_REF;
    nodeLinks.range[row * 2 + 1] = 0;
    nodeLinks.capacity[row] = 0;
    releaseRow(rows.nodes, nodes.nextUnused, row);
}

/** Makes space for new links, by leaving out the ones that aren't used any more, and with more rows when that isn't enough. */
export function reserveLinks(navMesh: NavMesh, count: number) {
    const { world, rows } = navMesh;
    const end = rows.links;
    if (end + count <= world.get(Links)!.count) return;
    const { range, capacity } = navMesh.nodeLinks;
    let taken = 0;
    for (let node = 0; node < rows.nodes.count; node++) taken += capacity[node];
    // The links are copied to the rows after them first, because they aren't in the order of the nodes.
    reserve(world.get(Links)!, Math.max((taken + count) * (end === 0 ? 1 : 2), end + taken));
    let to = end;
    for (let node = 0; node < rows.nodes.count; node++) {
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

function setLinkCapacity(navMesh: NavMesh, node: number, capacity: number) {
    reserveLinks(navMesh, capacity);
    const { rows, nodeLinks } = navMesh;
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
    const { links } = navMesh;
    const { entity: entities } = navMesh.nodes;
    const { range } = navMesh.nodeLinks;
    const first = range[from * 2];
    const end = first + range[from * 2 + 1];
    let kept = first;
    for (let link = first; link < end; link++) {
        if ((entities[links.to[link]] as Entity).targetFor(PartOf) === owner) continue;
        if (kept !== link) copyLinks(navMesh, kept, link, 1);
        kept++;
    }
    range[from * 2 + 1] = kept - first;
}

/** Whether a link to another tile only covers a part of the edge. */
export function isPartial(packed: number): boolean {
    return ((packed >>> 8) & 0xff) !== INTERNAL_LINK && packed >>> 16 !== 0xff00;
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
