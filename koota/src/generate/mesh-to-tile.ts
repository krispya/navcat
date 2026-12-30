import type { World } from 'koota';
import type { Box3 } from 'math/shapes';
import { DetailMeshes, DetailTriangles, DetailVertices } from '../detail-mesh/traits';
import type { TileDetail, TilePolys } from '../nav-mesh/tile-data';
import { findPolyNeighbours } from '../nav-mesh/tile-polys';
import { MeshPolys, MeshPolyVertices, MeshVertices, PolyMesh } from '../poly-mesh/traits';
import { countVertices } from '../poly-mesh/vertices';

/** Copies the polygons of the `PolyMesh`, and finds their neighbours. */
export function polyMeshToTilePolys(world: World): TilePolys {
    const { bounds, cellSize, cellHeight, maxVerticesPerPoly, borderSize, width, height } = world.get(PolyMesh)!;
    const { vertex: polys } = world.get(MeshPolyVertices)!.columns;
    const { count, columns } = world.get(MeshPolys)!;
    const { count: vertexCount, columns: meshVertices } = world.get(MeshVertices)!;
    const { position } = meshVertices;
    const starts = new Int32Array(count + 1);
    for (let poly = 0; poly < count; poly++) {
        starts[poly + 1] = starts[poly] + countVertices(polys, poly * maxVerticesPerPoly, maxVerticesPerPoly);
    }
    const indices = new Int32Array(starts[count]);
    for (let poly = 0; poly < count; poly++) {
        const source = poly * maxVerticesPerPoly - starts[poly];
        for (let i = starts[poly]; i < starts[poly + 1]; i++) indices[i] = polys[source + i];
    }

    // Portals are found on the voxel grid, where the comparisons are exact.
    const portals: Box3 | null = borderSize > 0 ? [0, 0, 0, width, 0, height] : null;
    const neis = findPolyNeighbours(world, position, vertexCount, starts, indices, portals);

    const vertices = new Float64Array(vertexCount * 3);
    for (let v = 0; v < vertices.length; v += 3) {
        vertices[v] = bounds[0] + position[v] * cellSize;
        vertices[v + 1] = bounds[1] + position[v + 1] * cellHeight;
        vertices[v + 2] = bounds[2] + position[v + 2] * cellSize;
    }
    return { vertices, starts, indices, neis, areas: columns.area.slice(0, count), flags: columns.flags.slice(0, count) };
}

/** Copies the height detail of the polygons, leaving out the vertices that are also polygon vertices. */
export function polyMeshDetailToTileDetail(world: World, { starts, indices }: TilePolys): TileDetail {
    const { count: vertexCount, columns: detailVertices } = world.get(DetailVertices)!;
    const { count: triangleCount, columns: detailTriangles } = world.get(DetailTriangles)!;
    const { position } = detailVertices;
    const meshes = world.get(DetailMeshes)!.columns.range.slice(0, (starts.length - 1) * 4);
    const vertices = new Float64Array(vertexCount * 3 - indices.length * 3);
    let end = 0;
    for (let poly = 0; poly < starts.length - 1; poly++) {
        const corners = starts[poly + 1] - starts[poly];
        const first = meshes[poly * 4] + corners;
        const count = meshes[poly * 4 + 1] - corners;
        meshes[poly * 4] = end / 3;
        meshes[poly * 4 + 1] = count;
        for (let v = first * 3; v < (first + count) * 3; v++) vertices[end++] = position[v];
    }
    return { meshes, vertices, triangles: detailTriangles.corners.slice(0, triangleCount * 4) };
}
