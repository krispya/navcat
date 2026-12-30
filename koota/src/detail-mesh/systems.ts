import { system } from 'koota';
import { CompactHeightfield } from '../compact-heightfield/traits';
import { MeshPolys, MeshPolyVertices, PolyMesh } from '../poly-mesh/traits';
import { countVertices } from '../poly-mesh/vertices';
import { buildDraft, type DetailSettings, reserveDraft } from './draft';
import { fillPatch } from './height-patch';
import { DetailDraft, DetailMeshes, DetailPoints, DetailTriangles, DetailVertices, DraftTriangles } from './traits';

/**
 * Adds height detail to the polygons, so that their surface follows the heightfield.
 *
 * Heights are sampled every `sampleDistance` world units, and vertices are added until the surface is within `sampleMaxError`
 * of the samples. With a distance of 0 the polygons are only triangulated.
 */
export const buildPolyMeshDetail = system((world, sampleDistance: number, sampleMaxError: number) => {
    const { maxVerticesPerPoly, bounds, cellSize, cellHeight, borderSize, maxEdgeError } = world.get(PolyMesh)!;
    const { count: polyCount } = world.get(MeshPolys)!;
    const grid = world.get(CompactHeightfield)!;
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
    reserveDraft(world, settings);
    const detailVertices = world.get(DetailVertices)!;
    const detailTriangles = world.get(DetailTriangles)!;
    detailVertices.resize(0);
    detailTriangles.resize(0);
    world.get(DetailMeshes)!.resize(polyCount);

    const { region: regions } = world.get(MeshPolys)!.columns;
    const { vertex: polys } = world.get(MeshPolyVertices)!.columns;
    const { range } = world.get(DetailMeshes)!.columns;
    const { position: points } = world.get(DetailPoints)!.columns;
    const { corners: source } = world.get(DraftTriangles)!.columns;
    const draft = world.get(DetailDraft)!.columns;
    const offsetY = bounds[1] + grid.cellHeight;
    for (let poly = 0; poly < polyCount; poly++) {
        const start = poly * maxVerticesPerPoly;
        const corners = countVertices(polys, start, maxVerticesPerPoly);
        fillPatch(world, start, corners, regions[poly], settings);
        buildDraft(world, start, corners, settings);

        const pointCount = draft.pointCount[0];
        const triangleCount = draft.triangleCount[0];
        const firstVertex = detailVertices.count;
        const firstTriangle = detailTriangles.count;
        range[poly * 4] = firstVertex;
        range[poly * 4 + 1] = pointCount;
        range[poly * 4 + 2] = firstTriangle;
        range[poly * 4 + 3] = triangleCount;
        detailVertices.resize(firstVertex + pointCount);
        const { position: vertices } = detailVertices.columns;
        for (let p = 0; p < pointCount; p++) {
            const v = firstVertex + p;
            vertices[v * 3] = points[p * 3] + bounds[0];
            vertices[v * 3 + 1] = points[p * 3 + 1] + offsetY;
            vertices[v * 3 + 2] = points[p * 3 + 2] + bounds[2];
        }
        detailTriangles.resize(firstTriangle + triangleCount);
        const { corners: triangles } = detailTriangles.columns;
        for (let i = 0; i < triangleCount * 4; i++) triangles[firstTriangle * 4 + i] = source[i];
    }
});
