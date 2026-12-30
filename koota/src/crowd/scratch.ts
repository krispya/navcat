import type { Entity, World } from 'koota';
import { queryActions } from '../query/actions';
import { createWallSegments } from '../query/neighbourhood';
import { createNodePath } from '../query/node-path';
import { createRaycastResult } from '../query/raycast';
import { createStraightPath } from '../query/straight-path';
import { createSurfaceMove } from '../query/surface';
import { createRefList } from '../shared/lists';
import { CrowdScratch, MAX_WALLS } from './traits';

export function createCrowdScratch(): CrowdScratch {
    return {
        search: null,
        path: createNodePath(),
        merged: createRefList(),
        move: createSurfaceMove(),
        ray: createRaycastResult(),
        corners: createStraightPath(),
        nearby: createRefList(),
        walls: createWallSegments(),
        nearestWalls: new Int32Array(MAX_WALLS),
        wallDistances: new Float64Array(MAX_WALLS),
    };
}

/** The search for paths that are looked for right away. Searches keep a lot of memory, so a world has none until an agent needs it. */
export function takeQuickSearch(world: World): Entity {
    const scratch = world.get(CrowdScratch)!;
    scratch.search ??= queryActions(world).takeSlicedSearch();
    return scratch.search;
}
