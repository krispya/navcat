import type { World } from 'koota';
import type { Vec3 } from 'math';
import { resetNavMesh } from './nav-mesh/nav-mesh';
import { resetQueries } from './query/memory';

/**
 * Gives the world an empty nav mesh. Tile (0, 0) starts at `origin`, and tiles are `tileWidth` along x and `tileHeight` along z.
 *
 * Replaces the nav mesh that the world has. Then references to its nodes can't be used any more, and searches on it fail.
 *
 * The nav mesh doesn't know about the queries on it, so this gives the world what both of them need. It can't wait for the first query:
 * that can be inside a walk, where Koota only adds traits at the end.
 */
export function createNavMesh(world: World, origin: Vec3, tileWidth: number, tileHeight: number) {
    resetNavMesh(world, origin, tileWidth, tileHeight);
    resetQueries(world);
}
