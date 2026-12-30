// The steps that make a tile, and their order. Each is a system of its own domain.

import type { World } from 'koota';
import { buildCompactHeightfield, erodeWalkableArea } from '../compact-heightfield/systems';
import { buildContours } from '../contours/systems';
import { buildPolyMeshDetail } from '../detail-mesh/systems';
import {
    filterLedgeSpans,
    filterLowHangingWalkableObstacles,
    filterWalkableLowHeightSpans,
    sortSpans,
} from '../heightfield/systems';
import { NULL_AREA, WALKABLE_AREA } from '../input-mesh/traits';
import { createTile, type TileData } from '../nav-mesh/tile-data';
import { buildPolyMesh } from '../poly-mesh/systems';
import { MeshPolys, PolyMesh } from '../poly-mesh/traits';
import { buildDistanceField, buildRegions } from '../regions/systems';
import { polyMeshDetailToTileDetail, polyMeshToTilePolys } from './mesh-to-tile';
import type { NavMeshOptions } from './traits';

export function toVoxels({ walkableRadius, walkableClimb, walkableHeight, cellSize, cellHeight }: NavMeshOptions) {
    return {
        radius: Math.ceil(walkableRadius / cellSize),
        climb: Math.ceil(walkableClimb / cellHeight),
        height: Math.ceil(walkableHeight / cellHeight),
    };
}

/** Turns the heightfield into a tile. Returns null when there is no space to walk. */
export function buildTile(world: World, borderSize: number, x: number, y: number, options: NavMeshOptions): TileData | null {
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
