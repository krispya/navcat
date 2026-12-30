import { createActions, type World } from 'koota';
import type { Box3 } from 'math/shapes';
import { navMeshActions } from '../nav-mesh/actions';
import { createTile, type TileData } from '../nav-mesh/tile';
import { TileGrid } from '../nav-mesh/traits';
import { createNavMesh } from '../setup';
import { erodeWalkableArea } from './areas';
import { buildChunks, forEachChunkInRect } from './chunky-tri-mesh';
import { NULL_AREA, WALKABLE_AREA } from './common';
import { buildCompactHeightfield } from './compact-heightfield';
import { buildContours } from './contours';
import { filterLedgeSpans, filterLowHangingWalkableObstacles, filterWalkableLowHeightSpans } from './filters';
import { calculateGridSize, createHeightfield, sortSpans } from './heightfield';
import { calculateMeshBounds, markWalkableTriangles } from './input-mesh';
import { clearLogs } from './logs';
import { buildPolyMesh } from './poly-mesh';
import { buildPolyMeshDetail } from './poly-mesh-detail';
import { rasterizeTriangles } from './rasterize-triangles';
import { buildDistanceField, buildRegions } from './regions';
import { polyMeshDetailToTileDetail, polyMeshToTilePolys } from './tile-polys';
import {
    ChunkTriangles,
    InputTriangles,
    MeshPolys,
    type NavMeshOptions,
    PolyMesh,
    TiledBuild,
    type TiledNavMeshOptions,
} from './traits';

/** What to do with the geometry of a scene. */
export const generateActions = createActions((world) => {
    const { addTile, removeTile } = navMeshActions(world);

    return {
        /**
         * Generates a nav mesh with a single tile. Fine for small scenes.
         *
         * `positions` has 3 numbers per vertex, and `indices` has 3 vertices per triangle. The nav mesh becomes the one of the world. What
         * was left on the way stays in the traits of `traits.ts`, until the next build in the same world uses that memory again.
         */
        generateSoloNavMesh(positions: ArrayLike<number>, indices: ArrayLike<number>, options: NavMeshOptions) {
            clearLogs(world);
            if (indices.length === 0) return createNavMesh(world, [0, 0, 0], 0, 0);
            const bounds = calculateMeshBounds([0, 0, 0, 0, 0, 0], positions, indices);
            const [width, height] = calculateGridSize(bounds, options.cellSize);
            createHeightfield(world, width, height, bounds, options.cellSize, options.cellHeight);
            const areas = markInputTriangles(world, positions, indices, indices.length / 3, options.walkableSlopeAngle);
            rasterizeTriangles(world, positions, indices, areas, toVoxels(options).climb);

            const tile = buildTile(world, 0, 0, 0, options);
            const b = tile ? tile.bounds : bounds;
            createNavMesh(world, [b[0], b[1], b[2]], b[3] - b[0], b[5] - b[2]);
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
            clearLogs(world);
            const { tileSize, cellSize, cellHeight } = options;
            const size = tileSize * cellSize;
            if (indices.length === 0) return createNavMesh(world, [0, 0, 0], size, size);
            const b = calculateMeshBounds([0, 0, 0, 0, 0, 0], positions, indices);
            const [width, height] = calculateGridSize(b, cellSize);
            const update = changed && fitsLastBuild(world, b, options);
            if (!update) createNavMesh(world, [b[0], b[1], b[2]], size, size);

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

            buildChunks(world, positions, indices);
            const { corners } = world.get(ChunkTriangles)!.columns;
            const areas = markInputTriangles(
                world,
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
                    createHeightfield(world, cells, cells, bounds, cellSize, cellHeight);
                    forEachChunkInRect(world, bounds[0], bounds[2], bounds[3], bounds[5], (first, end) => {
                        rasterizeTriangles(
                            world,
                            positions,
                            corners.subarray(first * 3, end * 3),
                            areas.subarray(first, end),
                            voxels.climb,
                        );
                    });
                    const tile = buildTile(world, borderSize, x, y, options);
                    if (update) pending.push({ x, y, tile });
                    else if (tile) addTile(tile);
                }
            }
            for (const { x, y, tile } of pending) {
                if (tile) addTile(tile);
                else removeTile(x, y, 0);
            }
            if (!update)
                world.upsert(TiledBuild, { bounds: b, options: { ...options }, revision: world.get(TileGrid)!.revision });
        },
    };
});

/** Whether the nav mesh is from a tiled build with the same bounds and options, so that some of its tiles can be replaced. */
function fitsLastBuild(world: World, bounds: Box3, options: TiledNavMeshOptions): boolean {
    const last = world.get(TiledBuild);
    if (!last?.options || last.revision !== world.get(TileGrid)?.revision) return false;
    for (let i = 0; i < 6; i++) if (last.bounds[i] !== bounds[i]) return false;
    for (const key of Object.keys(last.options) as (keyof TiledNavMeshOptions)[]) {
        if (last.options[key] !== options[key]) return false;
    }
    return true;
}

/** Finds out which triangles can be walked on. Returns the areas of all of them. */
function markInputTriangles(
    world: World,
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    count: number,
    walkableSlopeAngle: number,
): Uint8Array {
    world.add(InputTriangles);
    const triangles = world.get(InputTriangles)!;
    triangles.resize(count);
    const areas = triangles.columns.area.subarray(0, count);
    areas.fill(NULL_AREA);
    markWalkableTriangles(positions, indices, areas, walkableSlopeAngle);
    return areas;
}

function toVoxels({ walkableRadius, walkableClimb, walkableHeight, cellSize, cellHeight }: NavMeshOptions) {
    return {
        radius: Math.ceil(walkableRadius / cellSize),
        climb: Math.ceil(walkableClimb / cellHeight),
        height: Math.ceil(walkableHeight / cellHeight),
    };
}

/** Turns the heightfield into a tile. Returns null when there is no space to walk. */
function buildTile(world: World, borderSize: number, x: number, y: number, options: NavMeshOptions): TileData | null {
    const { radius, climb, height } = toVoxels(options);
    sortSpans(world);
    filterLowHangingWalkableObstacles(world, climb);
    filterLedgeSpans(world, height, climb);
    filterWalkableLowHeightSpans(world, height);

    buildCompactHeightfield(world, height, climb);
    erodeWalkableArea(world, radius);
    buildDistanceField(world);
    buildRegions(world, borderSize, options.minRegionArea, options.mergeRegionArea);

    buildContours(world, options.maxSimplificationError, options.maxEdgeLength);
    buildPolyMesh(world, options.maxVerticesPerPoly);
    const { bounds } = world.get(PolyMesh)!;
    const meshPolys = world.get(MeshPolys)!;
    if (meshPolys.count === 0) return null;
    const { area, flags } = meshPolys.columns;
    for (let poly = 0; poly < meshPolys.count; poly++) {
        if (area[poly] === WALKABLE_AREA) area[poly] = NULL_AREA;
        if (area[poly] === NULL_AREA) flags[poly] = 1;
    }
    buildPolyMeshDetail(world, options.detailSampleDistance, options.detailSampleMaxError);

    const polys = polyMeshToTilePolys(world);
    return createTile(world, {
        x,
        y,
        layer: 0,
        bounds,
        polys,
        detail: polyMeshDetailToTileDetail(world, polys),
        cellSize: options.cellSize,
        cellHeight: options.cellHeight,
        walkableHeight: options.walkableHeight,
        walkableRadius: options.walkableRadius,
        walkableClimb: options.walkableClimb,
    });
}
