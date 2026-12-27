import type { World } from 'koota';
import type { int } from '../shared/integers';
import { columnsOf, overTables, reserveRows } from '../shared/tables';
import { MULTIPLE_REGIONS, NO_VERTEX } from './common';
import { BORDER_VERTEX, VERTEX } from './contours';
import { warn } from './logs';
import { previous } from './planar';
import { polyMerger, reservePolys } from './poly-merger';
import {
    Contour,
    ContourSet,
    ContourVertex,
    MergePolyVertex,
    MeshPoly,
    MeshPolyVertex,
    MeshVertex,
    PolyMesh,
    Triangle,
    VertexBucket,
} from './traits';
import { reserveCorners, triangulator } from './triangulator';

/** Vertices this close along y are the same. */
const Y_TOLERANCE = 2;

/** The number of vertices of the polygon at `start` in `MeshPolyVertex`, before the unused slots. */
export function countVertices(polys: Int32Array, start: number, maxVerticesPerPoly: number): number {
    let count = maxVerticesPerPoly;
    while (count > 0 && polys[start + count - 1] === NO_VERTEX) count--;
    return count;
}

/** Triangulates the contours, and merges the triangles into convex polygons. */
export function buildPolyMesh(world: World, maxVerticesPerPoly: number) {
    if (maxVerticesPerPoly < 3) throw new Error('polygons need at least 3 vertices');
    const { contourCount, bounds, width, height, cellSize, cellHeight, borderSize, maxError } = world.get(ContourSet)!;
    let largest = 0;
    let capacity = 0;
    if (contourCount > 0) {
        const { count: counts } = columnsOf(world, Contour);
        for (let contour = 0; contour < contourCount; contour++) {
            largest = Math.max(largest, counts[contour]);
            capacity += counts[contour];
        }
    }
    const bucketCount = 1 << Math.max(4, 32 - Math.clz32(capacity));
    reserveRows(world, Math.max(1, capacity), MeshVertex);
    reserveRows(world, bucketCount, VertexBucket);
    reserveRows(world, Math.max(1, capacity), MeshPoly);
    reserveRows(world, Math.max(1, capacity * maxVerticesPerPoly), MeshPolyVertex);
    reserveCorners(world, largest);
    reservePolys(world, largest, maxVerticesPerPoly);
    const { isOnBorder, next: chain } = columnsOf(world, MeshVertex);
    isOnBorder.fill(0, 0, capacity);
    chain.fill(0, 0, capacity);
    columnsOf(world, VertexBucket).first.fill(0, 0, bucketCount);

    let vertexCount = 0;
    let polyCount = 0;
    // A tile can be empty, and then some tables have no rows and no columns yet.
    if (contourCount > 0) {
        // Everything has its rows by now, so the columns and the loops for them are looked up once, and not for every contour.
        const { start: starts, count: counts, region, area } = columnsOf(world, Contour);
        const { triangulate } = triangulator(world);
        const { mergePolys } = polyMerger(world);
        const { addCorners, setTriangles, copyMerged } = cornerLoops(world);
        const polys = columnsOf(world, MeshPoly);

        for (let contour = 0; contour < contourCount; contour++) {
            const count = counts[contour];
            if (count < 3) continue;
            // The vertices of the corners are kept after the polygons for now, where the merged ones overwrite them.
            const at = polyCount * maxVerticesPerPoly;
            vertexCount = addCorners(starts[contour] * VERTEX, count, at, bucketCount - 1, vertexCount);
            const triangleCount = triangulate(count);
            if (triangleCount < count - 2) warn(world, `buildPolyMesh: contour ${contour} overlaps itself`);

            setTriangles(triangleCount, maxVerticesPerPoly, at);
            const merged = mergePolys(triangleCount, maxVerticesPerPoly);
            // There are fewer polygons than corners, so there is space for these.
            copyMerged(merged * maxVerticesPerPoly, at);
            polys.region.fill(region[contour], polyCount, polyCount + merged);
            polys.area.fill(area[contour], polyCount, polyCount + merged);
            polyCount += merged;
        }
    }

    // Remove the vertices between regions on the border of the tile.
    for (let vertex = 0; vertex < vertexCount; ) {
        if (isOnBorder[vertex] === 0 || !canRemoveVertex(world, polyCount, maxVerticesPerPoly, vertex)) {
            vertex++;
            continue;
        }
        polyCount = removeVertex(world, vertexCount, polyCount, maxVerticesPerPoly, vertex);
        isOnBorder.copyWithin(vertex, vertex + 1, vertexCount);
        vertexCount--;
    }

    columnsOf(world, MeshPoly).flags.fill(0, 0, polyCount);
    world.upsert(PolyMesh, {
        vertexCount,
        polyCount,
        maxVerticesPerPoly,
        bounds: [...bounds],
        width,
        height,
        cellSize,
        cellHeight,
        borderSize,
        maxEdgeError: maxError,
    });
}

const vertexLoops = overTables([MeshVertex, VertexBucket], ({ position, next: chain }, { first }) => {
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

    return { getOrAddVertex };
});

/**
 * The loops over the corners and the triangles of a contour. They are here, and not in `buildPolyMesh`, so that they call the
 * loops of the triangulation, the merging and the vertices directly: V8 can write those into these then.
 */
const cornerLoops = overTables(
    [ContourVertex, MeshVertex, MeshPolyVertex, Triangle, MergePolyVertex],
    ({ point }, { isOnBorder }, { vertex: corners }, { corners: triangles }, { vertex: mergedCorners }, world) => {
        const { addCorner } = triangulator(world);
        const { setTriangle } = polyMerger(world);
        const { getOrAddVertex } = vertexLoops(world);

        /**
         * Gives the triangulation the `count` corners of the contour that starts at `start` in `ContourVertex.point`, and
         * finds or adds their vertices, which go to `MeshPolyVertex` from `at` on. Returns the new number of vertices.
         */
        function addCorners(start: int, count: int, at: int, bucketMask: int, vertexCount: int): number {
            for (let corner = 0; corner < count; corner++) {
                const v = start + corner * VERTEX;
                const x = point[v];
                const z = point[v + 2];
                addCorner(corner, x, z);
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
                setTriangle(t, maxVertices, a, b, c);
            }
        }

        /** Copies `count` vertices of the merged polygons to `at`. */
        function copyMerged(count: int, at: int) {
            for (let i = 0; i < count; i++) corners[at + i] = mergedCorners[i];
        }

        return { addCorners, setTriangles, copyMerged };
    },
);

/** Adds the first `count` polygons that were merged after the `polyCount` ones of the mesh. */
function addMerged(world: World, polyCount: number, count: number, maxVertices: number) {
    reserveRows(world, polyCount + count, MeshPoly);
    reserveRows(world, (polyCount + count) * maxVertices, MeshPolyVertex);
    const { vertex: merged } = columnsOf(world, MergePolyVertex);
    const { vertex: polys } = columnsOf(world, MeshPolyVertex);
    const start = polyCount * maxVertices;
    for (let i = 0; i < count * maxVertices; i++) polys[start + i] = merged[i];
}

function usesVertex(polys: Int32Array, poly: number, maxVertices: number, vertex: number): boolean {
    for (let i = poly * maxVertices; i < (poly + 1) * maxVertices; i++) if (polys[i] === vertex) return true;
    return false;
}

/** Calls `f` with the vertices of every edge of a polygon, starting with the edge that ends at the first vertex. */
function forEachEdge(polys: Int32Array, poly: number, maxVertices: number, f: (a: number, b: number) => void) {
    const start = poly * maxVertices;
    const count = countVertices(polys, start, maxVertices);
    for (let i = 0; i < count; i++) f(polys[start + previous(i, count)], polys[start + i]);
}

function canRemoveVertex(world: World, polyCount: number, maxVertices: number, vertex: number): boolean {
    const { vertex: polys } = columnsOf(world, MeshPolyVertex);
    let remainingEdges = 0;
    /** the vertices connected to this one, and how many polygons share the edge */
    const shared = new Map<number, number>();
    for (let poly = 0; poly < polyCount; poly++) {
        if (!usesVertex(polys, poly, maxVertices, vertex)) continue;
        let removed = 0;
        forEachEdge(polys, poly, maxVertices, (a, b) => {
            if (b === vertex) removed++;
            remainingEdges++;
            if (a !== vertex && b !== vertex) return;
            const other = a === vertex ? b : a;
            shared.set(other, (shared.get(other) ?? 0) + 1);
        });
        remainingEdges -= removed + 1;
    }
    // There have to be enough edges left for a polygon, and at most 2 open ones, or else the vertex joins separate parts of the
    // mesh.
    let open = 0;
    for (const count of shared.values()) if (count < 2) open++;
    return remainingEdges > 2 && open <= 2;
}

/** Removes a vertex and the polygons that use it, and fills the hole. Returns the new number of polygons. */
function removeVertex(world: World, vertexCount: number, polyCount: number, maxVertices: number, vertex: number): number {
    const { region: regions, area: areas } = columnsOf(world, MeshPoly);
    const { vertex: polys } = columnsOf(world, MeshPolyVertex);
    const { position } = columnsOf(world, MeshVertex);
    const edges: { a: number; b: number; region: number; area: number }[] = [];
    for (let poly = 0; poly < polyCount; ) {
        if (!usesVertex(polys, poly, maxVertices, vertex)) {
            poly++;
            continue;
        }
        const region = regions[poly];
        const area = areas[poly];
        forEachEdge(polys, poly, maxVertices, (a, b) => {
            if (a !== vertex && b !== vertex) edges.push({ a, b, region, area });
        });
        // The last polygon takes its place.
        polyCount--;
        polys.copyWithin(poly * maxVertices, polyCount * maxVertices, (polyCount + 1) * maxVertices);
        regions[poly] = regions[polyCount];
        areas[poly] = areas[polyCount];
    }

    position.copyWithin(vertex * 3, vertex * 3 + 3, vertexCount * 3);
    for (let i = 0; i < polyCount * maxVertices; i++) if (polys[i] > vertex) polys[i]--;
    for (const edge of edges) {
        if (edge.a > vertex) edge.a--;
        if (edge.b > vertex) edge.b--;
    }
    if (edges.length === 0) return polyCount;

    // Join the edges into the outline of the hole.
    const hole = [{ vertex: edges[0].a, region: edges[0].region, area: edges[0].area }];
    for (let hasJoined = true; hasJoined && edges.length > 0; ) {
        hasJoined = false;
        for (let i = 0; i < edges.length; ) {
            const { a, b, region, area } = edges[i];
            if (hole[0].vertex === b) hole.unshift({ vertex: a, region, area });
            else if (hole[hole.length - 1].vertex === a) hole.push({ vertex: b, region, area });
            else {
                i++;
                continue;
            }
            edges[i] = edges[edges.length - 1];
            edges.pop();
            hasJoined = true;
        }
    }

    reserveCorners(world, hole.length);
    reservePolys(world, hole.length, maxVertices);
    const { addCorner, triangulate } = triangulator(world);
    for (const [corner, { vertex: v }] of hole.entries()) addCorner(corner, position[v * 3], position[v * 3 + 2]);
    const triangleCount = triangulate(hole.length);
    if (triangleCount < hole.length - 2) warn(world, 'removeVertex: the hole overlaps itself');

    const { corners: triangles } = columnsOf(world, Triangle);
    const { setTriangle, mergePolys } = polyMerger(world);
    const newRegions: number[] = [];
    const newAreas: number[] = [];
    for (let t = 0; t < triangleCount; t++) {
        const a = hole[triangles[t * 3]];
        const b = hole[triangles[t * 3 + 1]];
        const c = hole[triangles[t * 3 + 2]];
        setTriangle(t, maxVertices, a.vertex, b.vertex, c.vertex);
        newRegions.push(a.region === b.region && b.region === c.region ? a.region : MULTIPLE_REGIONS);
        newAreas.push(a.area);
    }
    const merged = mergePolys(triangleCount, maxVertices, (a, b) => {
        if (newRegions[a] !== newRegions[b]) newRegions[a] = MULTIPLE_REGIONS;
        for (const list of [newRegions, newAreas]) {
            list[b] = list[list.length - 1];
            list.pop();
        }
    });
    addMerged(world, polyCount, merged, maxVertices);
    const added = columnsOf(world, MeshPoly);
    added.region.set(newRegions, polyCount);
    added.area.set(newAreas, polyCount);
    return polyCount + merged;
}
