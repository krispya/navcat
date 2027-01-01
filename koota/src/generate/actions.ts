import { createActions, type World } from 'koota';
import { vec3 } from 'math';
import { type Box3, box3 } from 'math/shapes';
import { buildLogActions } from '../build-log/actions';
import { calculateGridSize } from '../heightfield/grid';
import { rasterizeTriangles, resetHeightfield } from '../heightfield/rasterize';
import { buildChunks, forEachChunkInRect } from '../input-mesh/chunks';
import { calculateMeshBounds, markTriangles } from '../input-mesh/triangles';
import { navMeshActions } from '../nav-mesh/actions';
import type { TileData } from '../nav-mesh/tile-data';
import { TileGrid } from '../nav-mesh/traits';
import { createBuild } from './build';
import { buildTile, toVoxels } from './build-tile';
import { type NavMeshOptions, TiledBuild, TiledBuildOptions, type TiledNavMeshOptions } from './traits';

/** The memory of the builds that the actions run. A build is done when its action returns, so every world uses the same one. */
const build = createBuild();
const { inputMesh, heightfield } = build;

/** What to do with the geometry of a scene. */
export const generateActions = createActions((world) => {
    const { createNavMesh, addTile, removeTile } = navMeshActions(world);
    const log = buildLogActions(world);
    const { clearLogs } = log;

    return {
        /**
         * Generates a nav mesh with a single tile. Fine for small scenes.
         *
         * `positions` has 3 numbers per vertex, and `indices` has 3 vertices per triangle. The nav mesh becomes the one of the world.
         */
        generateSoloNavMesh(positions: ArrayLike<number>, indices: ArrayLike<number>, options: NavMeshOptions) {
            clearLogs();
            if (indices.length === 0) return createNavMesh(vec3.create(), 0, 0);
            const bounds = calculateMeshBounds(box3.create(), positions, indices);
            const [width, height] = calculateGridSize(bounds, options.cellSize);
            resetHeightfield(heightfield, width, height, bounds, options.cellSize, options.cellHeight);
            const areas = markTriangles(inputMesh, positions, indices, indices.length / 3, options.walkableSlopeAngle);
            rasterizeTriangles(log, heightfield, positions, indices, areas, toVoxels(options).climb);

            const tile = buildTile(log, build, 0, 0, 0, options);
            const b = tile ? tile.bounds : bounds;
            createNavMesh(box3.min(vec3.create(), b), b[3] - b[0], b[5] - b[2]);
            if (tile) addTile(tile);
        },

        /**
         * Generates a tiled nav mesh from all the current geometry. For a local edit, pass the union of the old and new
         * bounds of the changed triangles. Only tiles whose padded bounds touch it on the xz plane are replaced.
         * A first build, a change to the scene bounds or settings, or omitting the box builds the entire mesh.
         */
        generateTiledNavMesh(
            positions: ArrayLike<number>,
            indices: ArrayLike<number>,
            options: TiledNavMeshOptions,
            changed?: Box3,
        ) {
            clearLogs();
            const { tileSize, cellSize, cellHeight } = options;
            const size = tileSize * cellSize;
            if (indices.length === 0) return createNavMesh(vec3.create(), size, size);
            const b = calculateMeshBounds(box3.create(), positions, indices);
            const [width, height] = calculateGridSize(b, cellSize);
            const update = changed && fitsLastBuild(world, b, options);
            if (!update) createNavMesh(box3.min(vec3.create(), b), size, size);

            // The border includes walls outside the tile and the space needed to simplify its outline.
            const voxels = toVoxels(options);
            const borderSize = voxels.radius + 3;
            const border = borderSize * cellSize;
            const cells = tileSize + borderSize * 2;
            const range = (axis: 0 | 2, cells: number) => {
                let start = 0;
                let end = Math.ceil(cells / tileSize);
                if (update) {
                    // Compare the same padded coordinates as rasterization, including exact contact at a seam.
                    while (start < end && b[axis] + (start + 1) * size + border < changed[axis]) start++;
                    while (end > start && b[axis] + (end - 1) * size - border > changed[axis + 3]) end--;
                }
                return [start, end];
            };
            const [x0, x1] = range(0, width);
            const [y0, y1] = range(2, height);
            if (update && (x0 === x1 || y0 === y1)) return;

            buildChunks(inputMesh, positions, indices);
            const { corners } = inputMesh.chunkTriangles.columns;
            const areas = markTriangles(
                inputMesh,
                positions,
                corners,
                Math.floor(indices.length / 3),
                options.walkableSlopeAngle,
            );

            // Finish all replacements before changing the live mesh, in case a tile fails to build.
            const pending: { x: number; y: number; tile: TileData | null }[] = [];
            for (let x = x0; x < x1; x++) {
                for (let y = y0; y < y1; y++) {
                    const bounds: Box3 = [
                        b[0] + x * size - border,
                        b[1],
                        b[2] + y * size - border,
                        b[0] + (x + 1) * size + border,
                        b[4],
                        b[2] + (y + 1) * size + border,
                    ];
                    resetHeightfield(heightfield, cells, cells, bounds, cellSize, cellHeight);
                    forEachChunkInRect(inputMesh, bounds[0], bounds[2], bounds[3], bounds[5], (first, end) => {
                        rasterizeTriangles(
                            log,
                            heightfield,
                            positions,
                            corners.subarray(first * 3, end * 3),
                            areas.subarray(first, end),
                            voxels.climb,
                        );
                    });
                    const tile = buildTile(log, build, borderSize, x, y, options);
                    if (update) pending.push({ x, y, tile });
                    else if (tile) addTile(tile);
                }
            }
            for (const { x, y, tile } of pending) {
                if (tile) addTile(tile);
                else removeTile(x, y, 0);
            }
            if (update) return;
            world.set(TiledBuild, { bounds: b, revision: world.get(TileGrid)!.revision });
            world.set(TiledBuildOptions, options);
        },
    };
});

/** Whether the nav mesh is from a tiled build with the same bounds and options, so that some of its tiles can be replaced. */
function fitsLastBuild(world: World, bounds: Box3, options: TiledNavMeshOptions): boolean {
    const last = world.get(TiledBuild)!;
    if (last.revision !== world.get(TileGrid)!.revision || !box3.exactEquals(last.bounds, bounds)) return false;
    const lastOptions = world.get(TiledBuildOptions)!;
    for (const key of Object.keys(lastOptions) as (keyof TiledNavMeshOptions)[]) {
        if (lastOptions[key] !== options[key]) return false;
    }
    return true;
}
