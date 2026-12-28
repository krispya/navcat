import type { World } from 'koota';
import type { Vec3 } from 'math';
import { nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { nodesOf } from '../nav-mesh/tiles';
import { Links, NodeLinks, NodeRef, RowsInUse, Search, TileSource, Visits } from '../nav-mesh/traits';
import { overTables } from '../shared/tables';
import { CLOSED, MAIN_SEARCH, searchLoops } from './search';

/** The search doesn't use positions. */
const NOWHERE: Vec3 = [0, 0, 0];

export type FloodFill = {
    /** the nodes that can be reached, nearest first, including the start and off-mesh connections */
    reachable: number[];
    /** the polygons that can't be reached */
    unreachable: number[];
};

/** Following all links, as a loop over the columns of a world. */
export const floodLoops = overTables(
    [NodeRef, NodeLinks, Links, Search, Visits, TileSource],
    ({ ref: refs }, { range: ranges }, { to: ends }, { count: counts }, { node: visited }, { data: sources }, world) => {
        const { hasNode } = nodeLoops(world);
        const { resetSearch, addVisit, wasVisited } = searchLoops(world);

        function floodFill(starts: number[]): FloodFill {
            // The visits double as the queue of a breadth-first search.
            resetSearch(MAIN_SEARCH);
            for (const ref of starts) {
                if (!hasNode(ref) || wasVisited(MAIN_SEARCH, ref >>> 1)) continue;
                addVisit(MAIN_SEARCH, ref >>> 1, NOWHERE, -1, CLOSED);
            }
            for (let current = 0; current < counts[MAIN_SEARCH]; current++) {
                const node = visited[current];
                const linksEnd = ranges[node * 2] + ranges[node * 2 + 1];
                for (let link = ranges[node * 2]; link < linksEnd; link++) {
                    if (!wasVisited(MAIN_SEARCH, ends[link])) addVisit(MAIN_SEARCH, ends[link], NOWHERE, current, CLOSED);
                }
            }
            const reachable = Array.from(visited.subarray(0, counts[MAIN_SEARCH]), (index) => refs[index]);

            const unreachable: number[] = [];
            for (let tile = 0; tile < world.get(RowsInUse)!.tiles; tile++) {
                if (sources[tile] === null) continue;
                for (const node of nodesOf(navMeshOf(world), tile))
                    if (!wasVisited(MAIN_SEARCH, node)) unreachable.push(refs[node]);
            }
            return { reachable, unreachable };
        }

        return { floodFill };
    },
);

/**
 * Finds everything that can be reached by following links, for removing parts of a nav mesh that agents can't get to.
 * Starts that aren't valid are ignored.
 */
export function floodFill(world: World, starts: number[]): FloodFill {
    return loopsOf(navMeshOf(world)).flood.floodFill(starts);
}
