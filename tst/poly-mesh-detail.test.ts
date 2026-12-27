import { readFileSync } from 'node:fs';
import { describe, expect, test } from 'vitest';
import { generateSoloNavMesh } from '../blocks';
import { MESH_NULL_IDX } from '../src';

const fixture = JSON.parse(readFileSync(new URL('../bench/fixtures/nav-test.json', import.meta.url), 'utf8'));

describe('buildPolyMeshDetail', () => {
    test('triangulates polygon outlines when sampling is disabled', () => {
        const { intermediates } = generateSoloNavMesh(
            { positions: fixture.positions, indices: fixture.indices },
            {
                cellSize: 0.3,
                cellHeight: 0.15,
                walkableRadiusWorld: 0.1,
                walkableRadiusVoxels: 1,
                walkableClimbWorld: 0.5,
                walkableClimbVoxels: 4,
                walkableHeightWorld: 0.25,
                walkableHeightVoxels: 2,
                walkableSlopeAngleDegrees: 45,
                borderSize: 0,
                minRegionArea: 8,
                mergeRegionArea: 20,
                maxSimplificationError: 1.3,
                maxEdgeLength: 12,
                maxVerticesPerPoly: 5,
                detailSampleDistance: 0,
                detailSampleMaxError: 0.15,
            },
        );
        const { polyMesh, polyMeshDetail } = intermediates;

        expect(polyMesh.nPolys).toBeGreaterThan(0);
        expect(polyMeshDetail.nMeshes).toBe(polyMesh.nPolys);

        for (let i = 0; i < polyMesh.nPolys; i++) {
            const poly = polyMesh.polys.slice(i * polyMesh.maxVerticesPerPoly, (i + 1) * polyMesh.maxVerticesPerPoly);
            const nVertices = poly.filter((vertex) => vertex !== MESH_NULL_IDX).length;
            // no added vertices, and a triangle fan's worth of triangles
            expect(polyMeshDetail.meshes[i * 4 + 1]).toBe(nVertices);
            expect(polyMeshDetail.meshes[i * 4 + 3]).toBe(nVertices - 2);
        }
    });
});
