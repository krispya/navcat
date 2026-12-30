import type { Entity, World } from 'koota';
import type { Vec3 } from 'math';
import { nodeRow } from '../nav-mesh/nodes';
import { nodesOf } from '../nav-mesh/tiles';
import { MAIN_SEARCH, openMemory } from './memory';
import { addVisit, CLOSED, resetSearch, wasVisited } from './search';

/** The search doesn't use positions. */
const NOWHERE: Vec3 = [0, 0, 0];

export type FloodFill = {
    /** the nodes that can be reached, nearest first, including the start and off-mesh connections */
    reachable: Entity[];
    /** the polygons that can't be reached */
    unreachable: Entity[];
};

/**
 * Finds everything that can be reached by following links, for removing parts of a nav mesh that agents can't get to.
 * Starts that aren't valid are ignored.
 */
export function floodFill(world: World, starts: number[]): FloodFill {
    const memory = openMemory(world);
    const { navMesh } = memory;
    const { entity: refs } = navMesh.nodes;
    const { range: ranges } = navMesh.nodeLinks;
    const { to: ends } = navMesh.links;
    const { count: counts } = memory.searches;
    const { node: visited } = memory.visits;
    const { entity: tiles } = navMesh.tiles;
    // The visits double as the queue of a breadth-first search.
    resetSearch(memory, MAIN_SEARCH);
    for (const ref of starts) {
        const start = nodeRow(navMesh, ref);
        if (start === -1 || wasVisited(memory, MAIN_SEARCH, start)) continue;
        addVisit(memory, MAIN_SEARCH, start, NOWHERE, -1, CLOSED);
    }
    for (let current = 0; current < counts[MAIN_SEARCH]; current++) {
        const node = visited[current];
        const linksEnd = ranges[node * 2] + ranges[node * 2 + 1];
        for (let link = ranges[node * 2]; link < linksEnd; link++) {
            if (!wasVisited(memory, MAIN_SEARCH, ends[link])) addVisit(memory, MAIN_SEARCH, ends[link], NOWHERE, current, CLOSED);
        }
    }
    const reachable = Array.from(visited.subarray(0, counts[MAIN_SEARCH]), (row) => refs[row] as Entity);

    const unreachable: Entity[] = [];
    for (let tile = 0; tile < navMesh.rows.tiles.count; tile++) {
        if (tiles[tile] === -1) continue;
        for (const node of nodesOf(navMesh, tile))
            if (!wasVisited(memory, MAIN_SEARCH, node)) unreachable.push(refs[node] as Entity);
    }
    return { reachable, unreachable };
}
