import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import type { Scene } from '../../rust/tests/parity/scenes';
import { buildLogActions } from '../src/build-log/actions';
import { BuildLog } from '../src/build-log/traits';
import { buildCompactHeightfield, erodeWalkableArea } from '../src/compact-heightfield/systems';
import { OpenCells, OpenSpans } from '../src/compact-heightfield/traits';
import { buildContours, type ContourTessellation } from '../src/contours/systems';
import { ContourSet, Contours, ContourVertices, RawVertices } from '../src/contours/traits';
import { VERTEX } from '../src/contours/vertices';
import { buildPolyMeshDetail } from '../src/detail-mesh/systems';
import { DetailMeshes, DetailTriangles, DetailVertices } from '../src/detail-mesh/traits';
import { polyMeshDetailToTileDetail, polyMeshToTilePolys } from '../src/generate/mesh-to-tile';
import { heightfieldActions } from '../src/heightfield/actions';
import { calculateGridSize } from '../src/heightfield/grid';
import {
    filterLedgeSpans,
    filterLowHangingWalkableObstacles,
    filterWalkableLowHeightSpans,
    sortSpans,
} from '../src/heightfield/systems';
import { Cells, Heightfield, SolidSpans } from '../src/heightfield/traits';
import { WALKABLE_AREA } from '../src/input-mesh/traits';
import { calculateMeshBounds, markWalkableTriangles } from '../src/input-mesh/triangles';
import { navMeshActions } from '../src/nav-mesh/actions';
import { createTile, type TileData } from '../src/nav-mesh/tile-data';
import { buildPolyMesh } from '../src/poly-mesh/systems';
import { MeshPolys, MeshPolyVertices, MeshVertices, PolyMesh } from '../src/poly-mesh/traits';
import { buildDistanceField, buildLayerRegions, buildRegions, buildRegionsMonotone } from '../src/regions/systems';
import { Partition, SpanRegions } from '../src/regions/traits';
import type { Sections } from './parity';
import { recordNavMesh } from './queries';

export type Options = {
    cellSize: number;
    cellHeight: number;
    radius: number;
    climb: number;
    height: number;
    slope: number;
    borderSize: number;
    minRegionArea: number;
    mergeRegionArea: number;
    maxError: number;
    maxEdgeLength: number;
    maxVertices: number;
    sampleDistance: number;
    sampleMaxError: number;
    partition: 'watershed' | 'monotone' | 'layers';
    tessellation: ContourTessellation;
    /** 0 for a single tile */
    tileSize: number;
    editSolid?: (world: World) => void;
    edit?: (world: World, bounds: Box3) => void;
};

const DEFAULTS: Options = {
    cellSize: 0.15,
    cellHeight: 0.15,
    radius: 1,
    climb: 4,
    height: 2,
    slope: 45,
    borderSize: 0,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxError: 1.3,
    maxEdgeLength: 12,
    maxVertices: 5,
    sampleDistance: 0.9,
    sampleMaxError: 0.15,
    partition: 'watershed',
    tessellation: { wallEdges: true, areaEdges: false },
    tileSize: 0,
};

/** Generates a nav mesh step by step, and records what every step returns. */
export function generate(out: Sections, world: World, scene: Scene, overrides: Partial<Options> = {}) {
    const o = { ...DEFAULTS, ...overrides };
    const { tileSize, cellSize } = o;
    const b = calculateMeshBounds([0, 0, 0, 0, 0, 0], scene.positions, scene.indices);
    const [width, height] = calculateGridSize(b, cellSize);
    out.add('bounds', ...b, width, height);
    const { createNavMesh, addTile } = navMeshActions(world);
    if (tileSize === 0) {
        const tile = buildTile(out, world, scene, o, b, width, height, 0, 0);
        const { bounds } = tile;
        createNavMesh([bounds[0], bounds[1], bounds[2]], bounds[3] - bounds[0], bounds[5] - bounds[2]);
        addTile(tile);
    } else {
        const size = tileSize * cellSize;
        const border = o.borderSize * cellSize;
        const cells = tileSize + o.borderSize * 2;
        createNavMesh([b[0], b[1], b[2]], size, size);
        for (let x = 0; x < Math.ceil(width / tileSize); x++) {
            for (let y = 0; y < Math.ceil(height / tileSize); y++) {
                const bounds: Box3 = [
                    b[0] + x * size - border,
                    b[1],
                    b[2] + y * size - border,
                    b[0] + (x + 1) * size + border,
                    b[4],
                    b[2] + (y + 1) * size + border,
                ];
                const tile = buildTile(out, world, scene, o, bounds, cells, cells, x, y);
                if (tile.polyCount > 0) addTile(tile);
            }
        }
    }
    recordNavMesh(out, 'nav-mesh', world);
}

function buildTile(
    out: Sections,
    world: World,
    { positions, indices }: Scene,
    o: Options,
    bounds: Box3,
    width: number,
    height: number,
    x: number,
    y: number,
): TileData {
    const { createHeightfield, rasterizeTriangles } = heightfieldActions(world);
    buildLogActions(world).clearLogs();
    const triangleAreas = new Uint8Array(indices.length / 3);
    markWalkableTriangles(positions, indices, triangleAreas, o.slope);
    out.addAll('triangle-areas', triangleAreas);

    createHeightfield(width, height, bounds, o.cellSize, o.cellHeight);
    rasterizeTriangles(positions, indices, triangleAreas, o.climb);
    o.editSolid?.(world);
    sortSpans(world);
    recordSolid(out.at('heightfield'), world);
    filterLowHangingWalkableObstacles(world, o.climb);
    recordSolid(out.at('filter-low-hanging'), world);
    filterLedgeSpans(world, o.height, o.climb);
    recordSolid(out.at('filter-ledges'), world);
    filterWalkableLowHeightSpans(world, o.height);
    recordSolid(out.at('filter-low-height'), world);

    // Span 0 stands for a missing neighbour here, so that all indices are one higher than in the recording.
    buildCompactHeightfield(world, o.height, o.climb);
    const { count: spanCount, columns: spans } = world.get(OpenSpans)!;
    const { first: cells } = world.get(OpenCells)!.columns;
    for (let cell = 0; cell < width * height; cell++) {
        out.add('compact', cells[cell + 1] - cells[cell]);
        for (let i = cells[cell]; i < cells[cell + 1]; i++) {
            out.add('compact', spans.y[i], spans.h[i], spans.area[i]);
            for (let dir = 0; dir < 4; dir++) out.add('compact', spans.neighbours[i * 4 + dir] - 1);
        }
    }
    erodeWalkableArea(world, o.radius);
    out.addAll('erode', spans.area.subarray(1, spanCount));
    o.edit?.(world, bounds);
    out.addAll('areas', spans.area.subarray(1, spanCount));
    if (o.partition === 'watershed') {
        buildDistanceField(world);
        out.add('distances', world.get(Partition)!.maxDistance);
        out.addAll('distances', world.get(SpanRegions)!.columns.distance.subarray(1, spanCount));
        buildRegions(world, o.borderSize, o.minRegionArea, o.mergeRegionArea);
    } else if (o.partition === 'monotone') {
        buildRegionsMonotone(world, o.borderSize, o.minRegionArea, o.mergeRegionArea);
    } else {
        buildLayerRegions(world, o.borderSize, o.minRegionArea);
    }
    out.add('regions', world.get(Partition)!.maxRegions);
    out.addAll('regions', world.get(SpanRegions)!.columns.region.subarray(1, spanCount));

    buildContours(world, o.maxError, o.maxEdgeLength, o.tessellation);
    recordContours(out, world);

    buildPolyMesh(world, o.maxVertices);
    const mesh = world.get(PolyMesh)!;
    const { count: vertexCount } = world.get(MeshVertices)!;
    const { count: polyCount, columns: polyColumns } = world.get(MeshPolys)!;
    for (let i = 0; i < polyCount; i++) {
        if (polyColumns.area[i] === WALKABLE_AREA) polyColumns.area[i] = 0;
        // Some polygons can be excluded by the query filter.
        polyColumns.flags[i] = i % 11 === 10 ? 2 : 1;
    }
    out.add('poly-mesh', vertexCount, polyCount, ...mesh.bounds);
    out.addAll('poly-mesh', world.get(MeshVertices)!.columns.position, vertexCount * 3);
    out.addAll('poly-mesh', world.get(MeshPolyVertices)!.columns.vertex, polyCount * o.maxVertices);
    out.addAll('poly-mesh', polyColumns.region, polyCount);
    out.addAll('poly-mesh', polyColumns.area, polyCount);

    buildPolyMeshDetail(world, o.sampleDistance, o.sampleMaxError);
    const detailVertices = world.get(DetailVertices)!;
    const detailTriangles = world.get(DetailTriangles)!;
    out.addAll('detail', world.get(DetailMeshes)!.columns.range, polyCount * 4);
    out.addAll('detail', detailVertices.columns.position, detailVertices.count * 3);
    out.addAll('detail', detailTriangles.columns.corners, detailTriangles.count * 4);

    const polys = polyMeshToTilePolys(world);
    out.addAll('tile', polys.vertices);
    for (let i = 0; i < polyCount; i++) {
        const [start, end] = [polys.starts[i], polys.starts[i + 1]];
        out.add('tile', end - start);
        out.addAll('tile', polys.indices.subarray(start, end));
        out.addAll('tile', polys.neis.subarray(start, end));
    }
    const tileDetail = polyMeshDetailToTileDetail(world, polys);
    out.addAll('tile', tileDetail.meshes);
    out.addAll('tile', tileDetail.vertices);
    out.add('log-count', world.query(BuildLog).length);

    return createTile(world, {
        x,
        y,
        layer: 0,
        bounds: mesh.bounds,
        polys,
        detail: tileDetail,
        cellSize: o.cellSize,
        cellHeight: o.cellHeight,
        walkableHeight: o.height * o.cellHeight,
        walkableRadius: o.radius * o.cellSize,
        walkableClimb: o.climb * o.cellHeight,
    });
}

function recordSolid(out: number[], world: World) {
    const { width, height } = world.get(Heightfield)!;
    const { solid: cells } = world.get(Cells)!.columns;
    const { min, max, area } = world.get(SolidSpans)!.columns;
    for (let cell = 0; cell < width * height; cell++) {
        for (let i = cells[cell]; i < cells[cell + 1]; i++) out.push(min[i], max[i], area[i]);
        out.push(-1);
    }
}

function recordContours(out: Sections, world: World) {
    const { width, height, bounds } = world.get(ContourSet)!;
    const contours = world.get(Contours)!;
    const { region, area, start, count, rawStart, rawCount } = contours.columns;
    out.add('contours', contours.count, width, height, ...bounds);
    for (let i = 0; i < contours.count; i++) {
        out.add('contours', region[i], area[i], count[i], rawCount[i]);
        out.addAll(
            'contours',
            world.get(ContourVertices)!.columns.point.subarray(start[i] * VERTEX, (start[i] + count[i]) * VERTEX),
        );
        out.addAll(
            'contours',
            world.get(RawVertices)!.columns.point.subarray(rawStart[i] * VERTEX, (rawStart[i] + rawCount[i]) * VERTEX),
        );
    }
}

/** Rasterizes random shapes. */
export function addShapes(world: World, rand: () => number) {
    const { rasterizeSphere, rasterizeCapsule, rasterizeCylinder, rasterizeBox, rasterizeConvex } = heightfieldActions(world);
    const point = (): Vec3 => [rand() * 20 - 10, rand() * 3 - 1.2, rand() * 20 - 10];
    const offset = (size: number): Vec3 => [(rand() - 0.5) * size, (rand() - 0.5) * size, (rand() - 0.5) * size];
    const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    for (let i = 0; i < 6; i++) {
        rasterizeSphere(point(), 0.2 + rand(), 1, 4);
        let a = point();
        rasterizeCapsule(a, add(a, offset(5)), 0.2 + rand() * 0.6, 0, 4);
        a = point();
        rasterizeCylinder(a, add(a, i % 2 ? [0, 1.5, 0] : offset(5)), 0.2 + rand() * 0.6, 1, 4);
        const [x, y, z] = offset(1);
        const s = 0.3 + rand();
        rasterizeBox(
            point(),
            [
                [s, y, 0],
                [-y * 0.5, s * 0.5, 0],
                [0, 0, 0.4 + x * 0.3 + z * 0.1],
            ],
            1,
            4,
        );
        const v = point();
        const vertices = [v, add(v, offset(4)), add(v, offset(4)), add(v, offset(4))];
        rasterizeConvex(vertices, [0, 1, 2, 0, 2, 3, 0, 3, 1, 1, 3, 2], 1, 4);
    }
}
