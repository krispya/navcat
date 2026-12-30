import type { Entity, World } from 'koota';
import { vec3 } from 'math';
import { nodeRow } from '../nav-mesh/nodes';
import { nodesOf } from '../nav-mesh/tiles';
import { Links, NodeLinks, Nodes, Tiles, TilesInUse } from '../nav-mesh/traits';
import { MAIN_SEARCH, reserveMemory } from './memory';
import { addVisit, CLOSED, resetSearch, wasVisited } from './search';
import { Searches, VisitSlots, Visits } from './traits';

/** The search doesn't use positions. */
const NOWHERE = vec3.create();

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
    reserveMemory(world);
    const { entity: refs } = world.get(Nodes)!.columns;
    const { range: ranges } = world.get(NodeLinks)!.columns;
    const { to: ends } = world.get(Links)!.columns;
    const searches = world.get(Searches)!.columns;
    const visits = world.get(Visits)!.columns;
    const visitSlots = world.get(VisitSlots)!.columns;
    const { count: counts } = searches;
    const { node: visited } = visits;
    const { entity: tiles } = world.get(Tiles)!.columns;
    // The visits double as the queue of a breadth-first search.
    resetSearch(world, MAIN_SEARCH);
    for (const ref of starts) {
        const start = nodeRow(world, ref);
        if (start === -1 || wasVisited(searches, visitSlots, MAIN_SEARCH, start)) continue;
        addVisit(searches, visits, visitSlots, MAIN_SEARCH, start, NOWHERE, -1, CLOSED);
    }
    for (let current = 0; current < counts[MAIN_SEARCH]; current++) {
        const node = visited[current];
        const linksEnd = ranges[node * 2] + ranges[node * 2 + 1];
        for (let link = ranges[node * 2]; link < linksEnd; link++) {
            const to = ends[link];
            if (!wasVisited(searches, visitSlots, MAIN_SEARCH, to))
                addVisit(searches, visits, visitSlots, MAIN_SEARCH, to, NOWHERE, current, CLOSED);
        }
    }
    const reachable = Array.from(visited.subarray(0, counts[MAIN_SEARCH]), (row) => refs[row] as Entity);

    const unreachable: Entity[] = [];
    const { count: tileCount } = world.get(TilesInUse)!;
    for (let tile = 0; tile < tileCount; tile++) {
        if (tiles[tile] === -1) continue;
        for (const node of nodesOf(world, tile))
            if (!wasVisited(searches, visitSlots, MAIN_SEARCH, node)) unreachable.push(refs[node] as Entity);
    }
    return { reachable, unreachable };
}
