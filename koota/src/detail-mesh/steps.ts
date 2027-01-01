import type { BuildLogger } from '../build-log/actions';
import type { CompactHeightfield } from '../compact-heightfield/data';
import type { PolyMesh } from '../poly-mesh/data';
import { countVertices } from '../poly-mesh/vertices';
import type { Partition } from '../regions/data';
import { resize } from '../shared/rows';
import { step } from '../shared/step';
import type { DetailMesh } from './data';
import { buildDraft, type DetailSettings, reserveDraft } from './draft';
import { fillPatch } from './height-patch';

/**
 * Adds height detail to the polygons, so that their surface follows the heightfield.
 *
 * Heights are sampled every `sampleDistance` world units, and vertices are added until the surface is within `sampleMaxError`
 * of the samples. With a distance of 0 the polygons are only triangulated.
 */
export const buildPolyMeshDetail = step(function buildPolyMeshDetail(
    log: BuildLogger,
    compact: CompactHeightfield,
    partition: Partition,
    polyMesh: PolyMesh,
    detail: DetailMesh,
    sampleDistance: number,
    sampleMaxError: number,
) {
    const { maxVerticesPerPoly, bounds, cellSize, cellHeight, borderSize, maxEdgeError } = polyMesh;
    const { count: polyCount } = polyMesh.meshPolys;
    const grid = compact;
    const settings: DetailSettings = {
        gridWidth: grid.width,
        gridHeight: grid.height,
        borderSize,
        sampleDistance,
        sampleMaxError,
        cellSize,
        inverseCellSize: 1 / cellSize,
        cellHeight,
        searchRadius: Math.max(1, Math.ceil(maxEdgeError)),
    };
    reserveDraft(polyMesh, detail, settings);
    const detailVertices = detail.detailVertices;
    const detailTriangles = detail.detailTriangles;
    resize(detailVertices, 0);
    resize(detailTriangles, 0);
    resize(detail.detailMeshes, polyCount);

    const { region: regions } = polyMesh.meshPolys.columns;
    const { vertex: polys } = polyMesh.meshPolyVertices.columns;
    const { range } = detail.detailMeshes.columns;
    const { position: points } = detail.detailPoints.columns;
    const { corners: source } = detail.draftTriangles.columns;
    const offsetY = bounds[1] + grid.cellHeight;
    for (let poly = 0; poly < polyCount; poly++) {
        const start = poly * maxVerticesPerPoly;
        const corners = countVertices(polys, start, maxVerticesPerPoly);
        fillPatch(log, compact, partition, polyMesh, detail, start, corners, regions[poly], settings);
        buildDraft(log, polyMesh, detail, start, corners, settings);

        const { pointCount, triangleCount } = detail.detailDraft;
        const firstVertex = detailVertices.count;
        const firstTriangle = detailTriangles.count;
        range[poly * 4] = firstVertex;
        range[poly * 4 + 1] = pointCount;
        range[poly * 4 + 2] = firstTriangle;
        range[poly * 4 + 3] = triangleCount;
        resize(detailVertices, firstVertex + pointCount);
        const { position: vertices } = detailVertices.columns;
        for (let p = 0; p < pointCount; p++) {
            const v = firstVertex + p;
            vertices[v * 3] = points[p * 3] + bounds[0];
            vertices[v * 3 + 1] = points[p * 3 + 1] + offsetY;
            vertices[v * 3 + 2] = points[p * 3 + 2] + bounds[2];
        }
        resize(detailTriangles, firstTriangle + triangleCount);
        const { corners: triangles } = detailTriangles.columns;
        for (let i = 0; i < triangleCount * 4; i++) triangles[firstTriangle * 4 + i] = source[i];
    }
});
