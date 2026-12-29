import type { Entity, World } from 'koota';
import { navMeshOf } from '../src/nav-mesh/tables';
import { Node, OffMeshConnection, PartOf, Tile } from '../src/nav-mesh/traits';
import type { RefList } from '../src/shared/lists';

/** The names of the nodes of each world, by entity. The names of removed nodes stay, because paths can still have them. */
const worlds = new WeakMap<World, Map<number, number>>();

/**
 * Gives every node of a world the number that navcat uses as its reference, to compare results. It is made of the row, of whether the node
 * is an off-mesh connection, and of how many tiles there were before at the same place. Call this before the nav mesh is made.
 */
export function nameNodes(world: World): World {
    const names = new Map<number, number>();
    const sequences = new Map<string, number>();
    worlds.set(world, names);
    world.onAdd(Tile, (tile) => {
        const { x, y, layer, order } = navMeshOf(world).tilePositions;
        const { row } = tile.get(Tile)!;
        // The first tile of a new nav mesh.
        if (order[row] === 0) sequences.clear();
        const key = `${x[row]},${y[row]},${layer[row]}`;
        sequences.set(key, (sequences.get(key) ?? -1) + 1);
    });
    world.onAdd(PartOf, (node, owner) => {
        const { row } = node.get(Node)!;
        const connection = owner.get(OffMeshConnection);
        if (connection) {
            names.set(node, connection.sequence * 2 ** 32 + row * 2 + 1);
            return;
        }
        const { x, y, layer } = navMeshOf(world).tilePositions;
        const tile = owner.get(Tile)!.row;
        names.set(node, sequences.get(`${x[tile]},${y[tile]},${layer[tile]}`)! * 2 ** 32 + row * 2);
    });
    return world;
}

/** The number that navcat has for a node, or -1. */
export function nameOf(world: World, node: Entity | number): number {
    if (node === -1) return -1;
    const name = worlds.get(world)!.get(node);
    if (name === undefined) throw new Error(`${node} was never a node`);
    return name;
}

export function namesOf(world: World, list: RefList): number[] {
    return Array.from(list.refs.subarray(0, list.length), (node) => nameOf(world, node));
}
