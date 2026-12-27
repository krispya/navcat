// The loops of all queries of a world.

import type { World } from 'koota';
import { nodeLoops } from '../nav-mesh/nodes';
import { closestLoops } from './closest';
import { filterLoops } from './filter-loops';
import { floodLoops } from './flood-fill';
import { neighbourhoodLoops } from './neighbourhood';
import { nodePathLoops } from './node-path';
import { pathLoops } from './path';
import { randomLoops } from './random';
import { rayLoops } from './raycast';
import { searchLoops } from './search';
import { slicedLoops } from './sliced-search';
import { straightLoops } from './straight-path';
import { surfaceLoops } from './surface';

/**
 * Makes the loops of the queries for the columns of the nav mesh as they are now. A query gets them with `loopsOf`, which only
 * calls this after a table got new columns: looking them up here takes longer than a short query.
 */
export function makeLoops(world: World) {
    return {
        nodes: nodeLoops(world),
        filter: filterLoops(world),
        closest: closestLoops(world),
        ray: rayLoops(world),
        search: searchLoops(world),
        sliced: slicedLoops(world),
        nodePath: nodePathLoops(world),
        straight: straightLoops(world),
        surface: surfaceLoops(world),
        path: pathLoops(world),
        neighbourhood: neighbourhoodLoops(world),
        random: randomLoops(world),
        flood: floodLoops(world),
    };
}

export type QueryLoops = ReturnType<typeof makeLoops>;
