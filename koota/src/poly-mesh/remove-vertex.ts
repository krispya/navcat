import type { World } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { MULTIPLE_REGIONS } from '../regions/config';
import { previous } from '../shared/planar';
import { mergePolys, reservePolys, setTriangle } from './poly-merger';
import {
    MergePolys,
    MergePolyVertices,
    MeshPolys,
    MeshPolyVertices,
    MeshVertices,
    PolygonCorners,
    PolygonTriangles,
} from './traits';
import { addCorner, reserveCorners, triangulate } from './triangulator';
import { countVertices } from './vertices';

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

export function canRemoveVertex(world: World, maxVertices: number, vertex: number): boolean {
    const { count: polyCount } = world.get(MeshPolys)!;
    const { vertex: polys } = world.get(MeshPolyVertices)!.columns;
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

/** Removes a vertex and the polygons that use it, and fills the hole. */
export function removeVertex(world: World, maxVertices: number, vertex: number) {
    const vertices = world.get(MeshVertices)!;
    const { position, isOnBorder } = vertices.columns;
    const { region: regions, area: areas } = world.get(MeshPolys)!.columns;
    const { vertex: polys } = world.get(MeshPolyVertices)!.columns;
    let polyCount = world.get(MeshPolys)!.count;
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
    world.get(MeshPolys)!.resize(polyCount);
    world.get(MeshPolyVertices)!.resize(polyCount * maxVertices);

    position.copyWithin(vertex * 3, vertex * 3 + 3, vertices.count * 3);
    isOnBorder.copyWithin(vertex, vertex + 1, vertices.count);
    vertices.resize(vertices.count - 1);
    for (let i = 0; i < polyCount * maxVertices; i++) if (polys[i] > vertex) polys[i]--;
    for (const edge of edges) {
        if (edge.a > vertex) edge.a--;
        if (edge.b > vertex) edge.b--;
    }
    if (edges.length === 0) return;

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
    const polygon = world.get(PolygonCorners)!.columns;
    for (const [corner, { vertex: v }] of hole.entries()) addCorner(polygon, corner, position[v * 3], position[v * 3 + 2]);
    const { corners: triangles } = world.get(PolygonTriangles)!.columns;
    const triangleCount = triangulate(polygon, triangles, hole.length);
    if (triangleCount < hole.length - 2) buildLogActions(world).warn('removeVertex: the hole overlaps itself');

    const merge = world.get(MergePolys)!.columns;
    const mergedVertices = world.get(MergePolyVertices)!.columns;
    const newRegions: number[] = [];
    const newAreas: number[] = [];
    for (let t = 0; t < triangleCount; t++) {
        const a = hole[triangles[t * 3]];
        const b = hole[triangles[t * 3 + 1]];
        const c = hole[triangles[t * 3 + 2]];
        setTriangle(merge, mergedVertices, t, maxVertices, a.vertex, b.vertex, c.vertex);
        newRegions.push(a.region === b.region && b.region === c.region ? a.region : MULTIPLE_REGIONS);
        newAreas.push(a.area);
    }
    const merged = mergePolys(world, triangleCount, maxVertices, (a, b) => {
        if (newRegions[a] !== newRegions[b]) newRegions[a] = MULTIPLE_REGIONS;
        for (const list of [newRegions, newAreas]) {
            list[b] = list[list.length - 1];
            list.pop();
        }
    });
    addMerged(world, merged, maxVertices, newRegions, newAreas);
}

/** Adds the first `count` polygons that were merged to the mesh. */
function addMerged(world: World, count: number, maxVertices: number, regions: readonly number[], areas: readonly number[]) {
    const polys = world.get(MeshPolys)!;
    const polyVertices = world.get(MeshPolyVertices)!;
    const poly = polys.count;
    const start = polyVertices.count;
    polys.resize(poly + count);
    polys.columns.region.set(regions, poly);
    polys.columns.area.set(areas, poly);
    polyVertices.resize(start + count * maxVertices);
    const { vertex: merged } = world.get(MergePolyVertices)!.columns;
    const { vertex } = polyVertices.columns;
    for (let i = 0; i < count * maxVertices; i++) vertex[start + i] = merged[i];
}
