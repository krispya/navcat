import { createWorld as createKootaWorld, type World } from 'koota';
import { subscribePathSearches } from './crowd/planning';
import { Bodies, Crowd, NearbyBodies } from './crowd/traits';
import { TiledBuild, TiledBuildOptions } from './generate/traits';
import {
    BvNodes,
    Faces,
    Links,
    Neighbours,
    Nodes,
    NodesInUse,
    OutlineEdges,
    Points,
    RowsInUse,
    TileGrid,
    TileNodes,
    Tiles,
    TilesInUse,
} from './nav-mesh/traits';
import { prepareSearches } from './query/memory';
import { OpenVisits, Searches, SearchesInUse, SearchPool, VisitSlots, Visits } from './query/traits';

/** A world with the traits of every domain that keeps state. An app can add its own. */
export function createWorld(): World {
    return prepareWorld(createKootaWorld());
}

/** Gives a world the traits of every domain that keeps state, when it comes from somewhere else or after `world.reset()`. */
export function prepareWorld(world: World): World {
    // The last tiled build, which a local edit has to fit
    world.add(TiledBuild, TiledBuildOptions);

    // The nav mesh
    world.add(TileGrid, NodesInUse, TilesInUse, RowsInUse);
    world.add(Nodes, Links);
    world.add(Points, Faces, OutlineEdges, Neighbours, BvNodes);
    world.add(Tiles, TileNodes);

    // Queries on it
    world.add(SearchPool, SearchesInUse, Searches, Visits, OpenVisits, VisitSlots);
    prepareSearches(world);

    // Its crowd
    world.add(Bodies, NearbyBodies);
    world.add(Crowd);
    subscribePathSearches(world);
    return world;
}
