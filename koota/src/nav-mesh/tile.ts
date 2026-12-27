import type { World } from 'koota';
import type { Box3 } from 'math/shapes';
import { reserveColumns } from '../shared/tables';
import { BV_LIMIT, buildBvTree } from './bv-tree';
import { BvItem } from './traits';

/** Marks an edge on the side of the tile. The low bits have the side: 0 is +x, 2 is +z, 4 is -x and 6 is -z. */
export const EXTERNAL_EDGE = 0x40000000;
/** Marks a detail triangle edge that is on the outline of its polygon. */
export const DETAIL_EDGE_BOUNDARY = 1;

/** The polygons of a tile, as columns. */
export type TilePolys = {
    /** x, y and z of every vertex, in world space */
    vertices: Float64Array;
    /** where each polygon starts in `indices` and `neis`, followed by the end of the last one */
    starts: Int32Array;
    /** the vertices of every polygon */
    indices: Int32Array;
    /** what is across every polygon edge: 0 for a wall, a polygon plus one, or `EXTERNAL_EDGE` */
    neis: Int32Array;
    areas: Uint8Array;
    flags: Int32Array;
};

/** Triangles that follow the surface inside each polygon more closely than the polygon itself. */
export type TileDetail = {
    /** for every polygon the first extra vertex, how many there are, the first triangle and how many there are */
    meshes: Int32Array;
    /** x, y and z of the vertices that aren't polygon vertices, in world space */
    vertices: Float64Array;
    /** three vertices local to the polygon, its own vertices first, and the edge flags */
    triangles: Uint8Array;
};

export type TileParams = {
    /** the position of the tile in the grid of tiles, along the x axis */
    x: number;
    /** the position of the tile in the grid of tiles, along the z axis */
    y: number;
    /** tiles at the same position need different layers */
    layer: number;
    bounds: Box3;
    polys: TilePolys;
    detail: TileDetail;
    /** The size of a voxel. For tiles that weren't made from voxels, use the precision required along x and z. */
    cellSize: number;
    cellHeight: number;
    /** the agent height in world units */
    walkableHeight: number;
    /** the agent radius in world units */
    walkableRadius: number;
    /** the highest ledge an agent can step on, in world units */
    walkableClimb: number;
};

/** Integers per polygon in `TileData.polys`. */
export const POLY = 8;
export const POLY_POINTS = 0;
export const POLY_CORNERS = 1;
export const POLY_POINT_COUNT = 2;
export const POLY_TRIANGLES = 3;
export const POLY_TRIANGLE_COUNT = 4;
export const POLY_EDGES = 5;
export const POLY_EDGE_COUNT = 6;

/** Numbers per edge in `TileData.slabs`. */
export const SLAB = 11;

/** A part of a nav mesh that can be added and removed on its own. */
export type TileData = Omit<TileParams, 'polys' | 'detail'> & {
    polyCount: number;
    /** where the data of each polygon is */
    polys: Int32Array;
    /** what is across every polygon edge, `starts` says where each polygon starts */
    neis: Int32Array;
    starts: Int32Array;
    areas: Uint8Array;
    flags: Int32Array;
    /**
     * For each polygon its corners, followed by the extra vertices of its detail mesh. Every polygon has a copy of its
     * own, so that a query reads the points of a polygon from one place.
     */
    points: Float64Array;
    /** the detail triangles of each polygon: three of its points, and the edge flags */
    triangles: Uint8Array;
    /**
     * The geometry of the detail triangles, for finding the height at a position. These have the layout of the columns of `Face`,
     * so that adding a tile copies each of them at once.
     */
    faces: TileFaces;
    /** the detail triangle edges on the outline of each polygon, for finding the closest position, as in `OutlineEdge` */
    edges: TileEdges;
    /** twice the area of each polygon */
    surfaces: Float64Array;
    /** the polygon, the edge and the side of every edge on the side of the tile */
    portals: Int32Array;
    /** for those edges the start and end point, the position across the side, and both ends along the side with heights */
    slabs: Float64Array;
    /** the units of the bounding volume tree per world unit */
    quantFactor: number;
    bvTree: Int32Array;
};

export type TileFaces = {
    /** the first corner (x, y, z) of every triangle */
    corner: Float64Array;
    /** The ways to the second and to the third corner. Their x and z are negated when that makes the area positive. */
    toSecond: Float64Array;
    toThird: Float64Array;
    /** twice the area on the xz plane, or -1 for a triangle without one */
    area: Float64Array;
};

export type TileEdges = {
    count: number;
    start: Float64Array;
    /** the way from the start to the end */
    way: Float64Array;
    /** the squared length on the xz plane */
    lengthSqr: Float64Array;
};

/** The start and end corner of the detail triangle edges, in the order they are checked. */
const EDGE_FROM = [2, 0, 1];
const EDGE_TO = [0, 1, 2];

/** Prepares a tile. This can be stored, or sent to another thread, and then be added to a nav mesh with `addTile`. */
export function createTile(world: World, params: TileParams): TileData {
    const { polys: source, detail, bounds, ...rest } = params;
    const { starts, indices, neis, vertices } = source;
    const polyCount = starts.length - 1;
    if (detail.meshes.length !== polyCount * 4) throw new Error('every polygon needs a detail mesh');
    if (neis.length !== indices.length) throw new Error('the poly neighbours are missing');

    const faceCount = detail.triangles.length / 4;
    let edgeCount = 0;
    for (let t = 3; t < detail.triangles.length; t += 4) {
        const flags = detail.triangles[t];
        for (let edge = 0; edge < 3; edge++) edgeCount += (flags >> (edge * 2)) & DETAIL_EDGE_BOUNDARY;
    }
    let portalCount = 0;
    for (let i = 0; i < neis.length; i++) portalCount += +((neis[i] & EXTERNAL_EDGE) !== 0);

    // Everything is in one buffer: making a typed array with memory of its own takes longer than filling a small one, and a
    // tile of a hundred polygons would spend a third of its time on that.
    const pointsLength = indices.length * 3 + detail.vertices.length;
    const floats = pointsLength + polyCount + faceCount * 10 + edgeCount * 7 + portalCount * SLAB;
    const integers = polyCount * POLY + portalCount * 3;
    const buffer = new ArrayBuffer(floats * 8 + integers * 4 + detail.triangles.length);
    let offset = 0;
    const f64 = (length: number) => {
        const view = new Float64Array(buffer, offset, length);
        offset += length * 8;
        return view;
    };
    const i32 = (length: number) => {
        const view = new Int32Array(buffer, offset, length);
        offset += length * 4;
        return view;
    };
    const points = f64(pointsLength);
    const surfaces = f64(polyCount);
    const faces: TileFaces = {
        corner: f64(faceCount * 3),
        toSecond: f64(faceCount * 3),
        toThird: f64(faceCount * 3),
        area: f64(faceCount),
    };
    const edges: TileEdges = { count: edgeCount, start: f64(edgeCount * 3), way: f64(edgeCount * 3), lengthSqr: f64(edgeCount) };
    const slabs = f64(portalCount * SLAB);
    const polys = i32(polyCount * POLY);
    const portals = i32(portalCount * 3);
    const triangles = new Uint8Array(buffer, offset, detail.triangles.length);
    const { bounds: boxes } = reserveColumns(world, Math.max(1, polyCount), BvItem);
    // Usually the units of the bounding volumes are cells.
    const size = Math.max(bounds[3] - bounds[0], bounds[4] - bounds[1], bounds[5] - bounds[2]);
    const quantFactor = Math.min(1 / params.cellSize, (BV_LIMIT - 2) / size);

    let point = 0;
    let triangle = 0;
    let outlineEdge = 0;
    let portal = 0;
    for (let poly = 0; poly < polyCount; poly++) {
        const start = starts[poly];
        const corners = starts[poly + 1] - start;
        if (corners > 256) throw new Error('a polygon can have at most 256 vertices');
        const firstPoint = point;
        for (let i = 0; i < corners; i++) {
            const v = indices[start + i] * 3;
            points[point++] = vertices[v];
            points[point++] = vertices[v + 1];
            points[point++] = vertices[v + 2];
        }
        const extra = detail.meshes[poly * 4] * 3;
        const extraEnd = extra + detail.meshes[poly * 4 + 1] * 3;
        for (let v = extra; v < extraEnd; v++) points[point++] = detail.vertices[v];
        const pointCount = (point - firstPoint) / 3;

        const firstTriangle = triangle;
        const firstEdge = outlineEdge;
        const source = detail.meshes[poly * 4 + 2] * 4;
        const sourceEnd = source + detail.meshes[poly * 4 + 3] * 4;
        for (let t = source; t < sourceEnd; t += 4) {
            const flags = detail.triangles[t + 3];
            for (let i = 0; i < 3; i++) {
                const v = detail.triangles[t + i];
                if (v >= pointCount) throw new Error('detail vertex out of range');
                triangles[triangle + i] = v;
            }
            triangles[triangle + 3] = flags;
            writeFace(faces, triangle / 4, points, firstPoint, triangles, triangle);
            for (let edge = 0; edge < 3; edge++) {
                if (!isOnOutline(flags, EDGE_FROM[edge])) continue;
                const from = firstPoint + triangles[triangle + EDGE_FROM[edge]] * 3;
                const to = firstPoint + triangles[triangle + EDGE_TO[edge]] * 3;
                writeEdge(edges, outlineEdge, points, from, to);
                outlineEdge++;
            }
            triangle += 4;
        }

        const at = poly * POLY;
        polys[at + POLY_POINTS] = firstPoint;
        polys[at + POLY_CORNERS] = corners;
        polys[at + POLY_POINT_COUNT] = pointCount;
        polys[at + POLY_TRIANGLES] = firstTriangle / 4;
        polys[at + POLY_TRIANGLE_COUNT] = (triangle - firstTriangle) / 4;
        polys[at + POLY_EDGES] = firstEdge;
        polys[at + POLY_EDGE_COUNT] = outlineEdge - firstEdge;

        let surface = 0;
        const x0 = points[firstPoint];
        const z0 = points[firstPoint + 2];
        for (let i = 2; i < corners; i++) {
            const b = firstPoint + i * 3 - 3;
            surface += (points[b + 3] - x0) * (points[b + 2] - z0) - (points[b] - x0) * (points[b + 5] - z0);
        }
        surfaces[poly] = surface;

        for (let edge = 0; edge < corners; edge++) {
            const nei = neis[start + edge];
            if ((nei & EXTERNAL_EDGE) === 0) continue;
            const side = nei & 0xff;
            portals[portal * 3] = poly;
            portals[portal * 3 + 1] = edge;
            portals[portal * 3 + 2] = side;
            writeSlab(
                slabs,
                portal * SLAB,
                points,
                firstPoint + edge * 3,
                firstPoint + (edge + 1 === corners ? 0 : edge + 1) * 3,
                side,
            );
            portal++;
        }

        for (let axis = 0; axis < 3; axis++) {
            let min = pointCount > 0 ? points[firstPoint + axis] : 0;
            let max = min;
            for (let p = firstPoint + axis + 3; p < point; p += 3) {
                min = Math.min(min, points[p]);
                max = Math.max(max, points[p]);
            }
            boxes[poly * 6 + axis] = pointCount > 0 ? (min - bounds[axis]) * quantFactor : 0;
            boxes[poly * 6 + axis + 3] = pointCount > 0 ? (max - bounds[axis]) * quantFactor : 0;
        }
    }

    return {
        ...rest,
        bounds,
        polyCount,
        polys,
        neis,
        starts,
        areas: source.areas,
        flags: source.flags,
        points,
        triangles,
        faces,
        edges,
        surfaces,
        portals,
        slabs,
        quantFactor,
        bvTree: buildBvTree(world, polyCount),
    };
}

function isOnOutline(flags: number, edge: number): boolean {
    return ((flags >> (edge * 2)) & DETAIL_EDGE_BOUNDARY) !== 0;
}

function writeEdge({ start, way, lengthSqr }: TileEdges, edge: number, points: Float64Array, a: number, b: number) {
    const x = points[b] - points[a];
    const z = points[b + 2] - points[a + 2];
    const at = edge * 3;
    start[at] = points[a];
    start[at + 1] = points[a + 1];
    start[at + 2] = points[a + 2];
    way[at] = x;
    way[at + 1] = points[b + 1] - points[a + 1];
    way[at + 2] = z;
    lengthSqr[edge] = x * x + z * z;
}

function writeFace(
    { corner, toSecond, toThird, area: areas }: TileFaces,
    face: number,
    points: Float64Array,
    first: number,
    triangles: Uint8Array,
    t: number,
) {
    const a = first + triangles[t] * 3;
    const b = first + triangles[t + 1] * 3;
    const c = first + triangles[t + 2] * 3;
    const abx = points[b] - points[a];
    const abz = points[b + 2] - points[a + 2];
    const acx = points[c] - points[a];
    const acz = points[c + 2] - points[a + 2];
    const area = acx * abz - acz * abx;
    const sign = area < 0 ? -1 : 1;
    const at = face * 3;
    corner[at] = points[a];
    corner[at + 1] = points[a + 1];
    corner[at + 2] = points[a + 2];
    toSecond[at] = abx * sign;
    toSecond[at + 1] = points[b + 1] - points[a + 1];
    toSecond[at + 2] = abz * sign;
    toThird[at] = acx * sign;
    toThird[at + 1] = points[c + 1] - points[a + 1];
    toThird[at + 2] = acz * sign;
    areas[face] = Math.abs(area) < 1e-6 ? -1 : area * sign;
}

function writeSlab(slabs: Float64Array, at: number, points: Float64Array, a: number, b: number, side: number) {
    for (let i = 0; i < 3; i++) {
        slabs[at + i] = points[a + i];
        slabs[at + 3 + i] = points[b + i];
    }
    // Along the side of a tile, positions vary in z on the x sides and in x on the z sides.
    const axis = side % 4 === 0 ? 2 : 0;
    const isAscending = points[a + axis] < points[b + axis];
    const min = isAscending ? a : b;
    const max = isAscending ? b : a;
    slabs[at + 6] = points[a + 2 - axis];
    slabs[at + 7] = points[min + axis];
    slabs[at + 8] = points[min + 1];
    slabs[at + 9] = points[max + axis];
    slabs[at + 10] = points[max + 1];
}
