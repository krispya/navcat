import { system } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { ContourSet, Contours, ContourVertices } from '../contours/traits';
import { BORDER_VERTEX, VERTEX } from '../contours/vertices';
import type { int } from '../shared/integers';
import { mergePolys, reservePolys, setTriangle } from './poly-merger';
import { canRemoveVertex, removeVertex } from './remove-vertex';
import {
    MergePolys,
    MergePolyVertices,
    MeshPolys,
    MeshPolyVertices,
    MeshVertices,
    PolygonCorners,
    PolygonTriangles,
    PolyMesh,
    VertexBuckets,
} from './traits';
import { addCorner, reserveCorners, triangulate } from './triangulator';

/** Vertices this close along y are the same. */
const Y_TOLERANCE = 2;

/** Triangulates the contours, and merges the triangles into convex polygons. */
export const buildPolyMesh = system((world, maxVerticesPerPoly: number) => {
    if (maxVerticesPerPoly < 3) throw new Error('polygons need at least 3 vertices');
    const { bounds, width, height, cellSize, cellHeight, borderSize, maxError } = world.get(ContourSet)!;
    const { count: contourCount, columns: contours } = world.get(Contours)!;
    const { start: starts, count: counts, region, area } = contours;
    let largest = 0;
    let capacity = 0;
    for (let contour = 0; contour < contourCount; contour++) {
        largest = Math.max(largest, counts[contour]);
        capacity += counts[contour];
    }
    const bucketCount = 1 << Math.max(4, 32 - Math.clz32(capacity));
    const vertices = world.get(MeshVertices)!;
    const buckets = world.get(VertexBuckets)!;
    const polys = world.get(MeshPolys)!;
    const polyVertices = world.get(MeshPolyVertices)!;
    // They start without what the last build left behind, and with space for the most that there can be.
    for (const table of [vertices, buckets, polys]) table.resize(0);
    vertices.resize(capacity);
    buckets.resize(bucketCount);
    polys.resize(capacity);
    polyVertices.resize(capacity * maxVerticesPerPoly);
    reserveCorners(world, largest);
    reservePolys(world, largest, maxVerticesPerPoly);

    const { position, next: chain, isOnBorder } = vertices.columns;
    const { first } = buckets.columns;
    const { point } = world.get(ContourVertices)!.columns;
    const { vertex: corners } = polyVertices.columns;
    const { corners: triangles } = world.get(PolygonTriangles)!.columns;
    const polygon = world.get(PolygonCorners)!.columns;
    const merge = world.get(MergePolys)!.columns;
    const mergedVertices = world.get(MergePolyVertices)!.columns;
    let vertexCount = 0;
    let polyCount = 0;
    for (let contour = 0; contour < contourCount; contour++) {
        const count = counts[contour];
        if (count < 3) continue;
        // The vertices of the corners are kept after the polygons for now, where the merged ones overwrite them.
        const at = polyCount * maxVerticesPerPoly;
        vertexCount = addCorners(starts[contour] * VERTEX, count, at, bucketCount - 1, vertexCount);
        const triangleCount = triangulate(polygon, triangles, count);
        if (triangleCount < count - 2) buildLogActions(world).warn(`buildPolyMesh: contour ${contour} overlaps itself`);

        setTriangles(triangleCount, maxVerticesPerPoly, at);
        const merged = mergePolys(world, triangleCount, maxVerticesPerPoly);
        // There are fewer polygons than corners, so there is space for these.
        for (let i = 0; i < merged * maxVerticesPerPoly; i++) corners[at + i] = mergedVertices.vertex[i];
        polys.columns.region.fill(region[contour], polyCount, polyCount + merged);
        polys.columns.area.fill(area[contour], polyCount, polyCount + merged);
        polyCount += merged;
    }
    vertices.resize(vertexCount);
    polys.resize(polyCount);
    polyVertices.resize(polyCount * maxVerticesPerPoly);

    // Remove the vertices between regions on the border of the tile.
    for (let vertex = 0; vertex < vertices.count; ) {
        if (vertices.columns.isOnBorder[vertex] === 0 || !canRemoveVertex(world, maxVerticesPerPoly, vertex)) vertex++;
        else removeVertex(world, maxVerticesPerPoly, vertex);
    }

    world.set(PolyMesh, {
        maxVerticesPerPoly,
        bounds: [...bounds],
        width,
        height,
        cellSize,
        cellHeight,
        borderSize,
        maxEdgeError: maxError,
    });

    /**
     * Gives the triangulation the `count` corners of the contour that starts at `start` in `ContourVertices.point`, and
     * finds or adds their vertices, which go to `MeshPolyVertices` from `at` on. Returns the new number of vertices.
     */
    function addCorners(start: int, count: int, at: int, bucketMask: int, vertexCount: int): number {
        for (let corner = 0; corner < count; corner++) {
            const v = start + corner * VERTEX;
            const x = point[v];
            const z = point[v + 2];
            addCorner(polygon, corner, x, z);
            const vertex = getOrAddVertex(bucketMask, vertexCount, x, point[v + 1], z);
            if (vertex === vertexCount) vertexCount++;
            if ((point[v + 3] & BORDER_VERTEX) !== 0) isOnBorder[vertex] = 1;
            corners[at + corner] = vertex;
        }
        return vertexCount;
    }

    /** Gives the merging the triangles of the contour with its vertices from `at` on. */
    function setTriangles(count: int, maxVertices: int, at: int) {
        for (let t = 0; t < count; t++) {
            const a = corners[at + triangles[t * 3]];
            const b = corners[at + triangles[t * 3 + 1]];
            const c = corners[at + triangles[t * 3 + 2]];
            setTriangle(merge, mergedVertices, t, maxVertices, a, b, c);
        }
    }

    /** Returns the first vertex that was added near a position, or adds it as vertex `count`. */
    function getOrAddVertex(bucketMask: int, count: int, x: int, y: int, z: int): number {
        const hash = Math.imul(x, 0x8da6b343) ^ Math.imul(z, 0xd8163841);
        const bucket = (hash ^ (hash >>> 15)) & bucketMask;
        let last = 0;
        for (let v = first[bucket]; v !== 0; v = chain[v - 1]) {
            const at = (v - 1) * 3;
            const dy = position[at + 1] - y;
            if (position[at] === x && position[at + 2] === z && dy <= Y_TOLERANCE && dy >= -Y_TOLERANCE) return v - 1;
            last = v;
        }
        position[count * 3] = x;
        position[count * 3 + 1] = y;
        position[count * 3 + 2] = z;
        if (last === 0) first[bucket] = count + 1;
        else chain[last - 1] = count + 1;
        return count;
    }
});
