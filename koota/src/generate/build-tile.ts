// The steps that make a tile, and their order. Each is a function of its own domain.

import type { BuildLogger } from '../build-log/actions';
import { buildCompactHeightfield, erodeWalkableArea } from '../compact-heightfield/steps';
import { buildContours } from '../contours/steps';
import { buildPolyMeshDetail } from '../detail-mesh/steps';
import {
    filterLedgeSpans,
    filterLowHangingWalkableObstacles,
    filterWalkableLowHeightSpans,
    sortSpans,
} from '../heightfield/steps';
import { NULL_AREA, WALKABLE_AREA } from '../input-mesh/data';
import { createTile, type TileData } from '../nav-mesh/tile-data';
import { buildPolyMesh } from '../poly-mesh/steps';
import { buildDistanceField, buildRegions } from '../regions/steps';
import type { int } from '../shared/integers';
import type { Build } from './build';
import { polyMeshDetailToTileDetail, polyMeshToTilePolys } from './mesh-to-tile';
import type { NavMeshOptions } from './traits';

export function toVoxels({ walkableRadius, walkableClimb, walkableHeight, cellSize, cellHeight }: NavMeshOptions) {
    return {
        radius: Math.ceil(walkableRadius / cellSize),
        climb: Math.ceil(walkableClimb / cellHeight),
        height: Math.ceil(walkableHeight / cellHeight),
    };
}

/** Turns the heightfield of a build into a tile. Returns null when there is no space to walk. */
export function buildTile(
    log: BuildLogger,
    build: Build,
    borderSize: int,
    x: number,
    y: number,
    options: NavMeshOptions,
): TileData | null {
    const { heightfield, compact, partition, contourSet, polyMesh, detail } = build;
    const { radius, climb, height } = toVoxels(options);
    sortSpans(heightfield);
    filterLowHangingWalkableObstacles(heightfield, climb);
    filterLedgeSpans(heightfield, height, climb);
    filterWalkableLowHeightSpans(heightfield, height);

    buildCompactHeightfield(log, heightfield, compact, height, climb);
    erodeWalkableArea(compact, radius);
    buildDistanceField(compact, partition);
    buildRegions(log, compact, partition, borderSize, options.minRegionArea, options.mergeRegionArea);

    buildContours(log, compact, partition, contourSet, options.maxSimplificationError, options.maxEdgeLength);
    buildPolyMesh(log, contourSet, polyMesh, options.maxVerticesPerPoly);
    const { meshPolys } = polyMesh;
    if (meshPolys.count === 0) return null;
    const { area, flags } = meshPolys.columns;
    for (let poly = 0; poly < meshPolys.count; poly++) {
        if (area[poly] === WALKABLE_AREA) area[poly] = NULL_AREA;
        if (area[poly] === NULL_AREA) flags[poly] = 1;
    }
    buildPolyMeshDetail(log, compact, partition, polyMesh, detail, options.detailSampleDistance, options.detailSampleMaxError);

    const polys = polyMeshToTilePolys(polyMesh);
    return createTile({
        x,
        y,
        layer: 0,
        bounds: polyMesh.bounds,
        polys,
        detail: polyMeshDetailToTileDetail(detail, polys),
        cellSize: options.cellSize,
        cellHeight: options.cellHeight,
        walkableHeight: options.walkableHeight,
        walkableRadius: options.walkableRadius,
        walkableClimb: options.walkableClimb,
    });
}
