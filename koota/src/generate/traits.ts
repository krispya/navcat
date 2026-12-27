// The data of building a nav mesh. A world builds one tile at a time.
//
// What there are many of are entities of their own, see `shared/tables.ts`: their index is the row in their table. The settings
// and the sizes are traits of the world. The next build in the same world uses the same entities again, and what a trait holds
// is overwritten by then.
//
// The Koota optimizer reads traits from files that only import packages, so everything else here is a type.

import { f64, i32, trait, u8, u16 } from 'koota';
import type { Box3 } from 'math/shapes';

// --- input ---

/** A triangle of the mesh that a nav mesh is generated for. */
export const InputTriangle = trait({
    /** the area that its surface gets */
    area: u8(0),
}).setStorage('table');

/** The triangles of the mesh, sorted into chunks that are near each other on the xz plane. */
export const ChunkyTriMesh = trait({
    chunkCount: 0,
    triangleCount: 0,
}).setStorage('table');

/** A group of triangles, or of other chunks when `count` is 0. */
export const Chunk = trait({
    /** the minimum x and z, and the maximum x and z */
    bounds: f64([0, 0, 0, 0]),
    /** the first `ChunkTriangle`, and how many there are */
    first: i32(0),
    count: i32(0),
    /** where to go on to skip everything below this one */
    next: i32(0),
}).setStorage('table');

export const ChunkTriangle = trait({
    /** three vertices of the mesh */
    corners: i32([0, 0, 0]),
    /** the minimum x and z, and the maximum x and z of each triangle, before they are sorted */
    bounds: f64([0, 0, 0, 0]),
    /** the triangle that goes there */
    order: i32(0),
}).setStorage('table');

// --- the grid ---

/** The grid that shapes are rasterized to. */
export const Heightfield = trait<{ width: number; height: number; bounds: Box3; cellSize: number; cellHeight: number }>({
    /** cells along x */
    width: 0,
    /** cells along z */
    height: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
}).setStorage('table');

/** The open space above the walkable spans of a `Heightfield`. */
export const CompactHeightfield = trait<{
    width: number;
    height: number;
    bounds: Box3;
    cellSize: number;
    cellHeight: number;
    walkableHeightVoxels: number;
    walkableClimbVoxels: number;
    borderSize: number;
    maxDistance: number;
    maxRegions: number;
    spanCount: number;
}>({
    width: 0,
    height: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
    walkableHeightVoxels: 0,
    walkableClimbVoxels: 0,
    borderSize: 0,
    /** the largest `OpenSpan.distance` */
    maxDistance: 0,
    /** the largest `OpenSpan.region` */
    maxRegions: 0,
    /** how many open spans there are, including the first one, which stands for a missing neighbour */
    spanCount: 0,
}).setStorage('table');

/**
 * A cell of the grid, at `x + z * width`. Cells hold the first of their spans, and end where the spans of the next cell start.
 * There is one more after the last.
 */
export const Cell = trait({
    /** where the lowest span is in `SolidSlot.span`, or 0 */
    slot: i32(0),
    /** the lowest `SolidSpan` */
    solid: i32(0),
    /** the lowest `OpenSpan` */
    open: i32(0),
}).setStorage('table');

// --- solid spans ---

/** A solid span while shapes are rasterized, as an element of a linked list per cell. The first slot isn't used. */
export const SolidSlot = trait({
    /** where the next span up is, or 0, the bottom, the top and the area */
    span: i32([0, 0, 0, 0]),
}).setStorage('table');

/** Which slots are taken. There is one of these. */
export const SolidSlots = trait({
    /** the end of the slots that were ever used, as an index into `SolidSlot.span` */
    end: i32(0),
    /** the first of a linked list of slots that aren't used any more, or 0 */
    unused: i32(0),
}).setStorage('table');

/** A solid span, sorted by cell and from bottom to top. */
export const SolidSpan = trait({
    min: u16(0),
    max: u16(0),
    /** the bottom of the span above, or `MAX_HEIGHT` */
    ceiling: u16(0),
    area: u8(0),
}).setStorage('table');

// --- open spans ---

/**
 * The open space above a walkable span, sorted by cell and from bottom to top.
 *
 * The first one stands for a missing neighbour. It has no area, no region and no neighbours of its own, so that looking up what
 * is across an edge doesn't need a special case.
 */
export const OpenSpan = trait({
    /** the height of the floor, in voxels */
    y: u16(0),
    /** the free space above the floor, at most 255 */
    h: u8(0),
    area: u8(0),
    /** the region it is in, or 0 */
    region: u16(0),
    /** the distance to the nearest border of its area */
    distance: u16(0),
    /** the spans that can be reached in every direction, or 0 */
    neighbours: i32([0, 0, 0, 0]),
}).setStorage('table');

/** What steps keep about open spans while they run. On the same entities as `OpenSpan`. */
export const SpanScratch = trait({
    /**
     * A distance, for any step to use. Whole numbers up to 0xffff, as floating-point numbers because V8 has an instruction for
     * the smallest of two of those.
     */
    value: f64(0),
    /** a bit per direction, for the outlines */
    edges: u8(0),
    /** the region it was assigned to while partitioning, and how far that has spread */
    label: i32(0),
    /** three lists of spans one after the other, each with space for all of them */
    queue: i32([0, 0, 0]),
    /** pairs of a span and its new label */
    changes: i32([0, 0]),
    /** a list of spans */
    stack: i32(0),
}).setStorage('table');

/** The open spans of a level, which is half of their distance, for watershed partitioning. They are in `SpanScratch.queue`. */
export const DistanceLevel = trait({
    start: i32(0),
    /** where the next one goes while they are sorted */
    next: i32(0),
}).setStorage('table');

// --- regions ---

/** What there is to count about a region, by its id. */
export const RegionCount = trait({
    spans: i32(0),
    /** an open span in it, or on its outline */
    start: i32(0),
    /** the id it gets */
    newId: u16(0),
}).setStorage('table');

/** A region while small ones are merged, by the id that it had first. */
export const Region = trait({
    /** changes when it is merged into another one, and is 0 when it is removed */
    id: i32(0),
    spanCount: i32(0),
    area: u8(0),
    isVisited: u8(0),
    /** it is above itself somewhere */
    overlaps: u8(0),
    touchesBorder: u8(0),
    /** the neighbouring regions, in order around the contour */
    connections: (): number[] => [],
    /** the regions above or below this one */
    floors: (): number[] => [],
    /** the regions that were merged into this one */
    members: (): number[] => [],
    /** the regions that have this one as a neighbour or floor */
    referrers: (): number[] => [],
}).setStorage('table');

// --- contours ---

/** The outlines of the regions. */
export const ContourSet = trait<{
    contourCount: number;
    bounds: Box3;
    cellSize: number;
    cellHeight: number;
    width: number;
    height: number;
    borderSize: number;
    maxError: number;
}>({
    contourCount: 0,
    /** without the border */
    bounds: [0, 0, 0, 0, 0, 0],
    cellSize: 0,
    cellHeight: 0,
    width: 0,
    height: 0,
    borderSize: 0,
    /** how far a simplified edge may be from the original one, in voxels */
    maxError: 0,
}).setStorage('table');

/** The outline of a region, or of a hole in it. */
export const Contour = trait({
    /** its first `ContourVertex` */
    start: i32(0),
    /** how many vertices it has, or 0 for a hole that was joined to the outline of its region */
    count: i32(0),
    /** its first `RawVertex` */
    rawStart: i32(0),
    rawCount: i32(0),
    region: u16(0),
    area: u8(0),
}).setStorage('table');

/** A vertex of a simplified contour. */
export const ContourVertex = trait({
    /** x, y and z in voxels, and what is across the edge that starts there */
    point: i32([0, 0, 0, 0]),
}).setStorage('table');

/** A vertex of a contour before it is simplified. */
export const RawVertex = trait({
    point: i32([0, 0, 0, 0]),
}).setStorage('table');

/** The vertices that a contour keeps when it is simplified, as indices of its raw ones. */
export const OutlineVertex = trait({
    index: i32(0),
    /** the ends of the edges that still have to be split */
    pending: i32(0),
}).setStorage('table');

// --- polygons ---

/** Convex polygons that cover the walkable space, in voxels. */
export const PolyMesh = trait<{
    vertexCount: number;
    polyCount: number;
    maxVerticesPerPoly: number;
    bounds: Box3;
    width: number;
    height: number;
    cellSize: number;
    cellHeight: number;
    borderSize: number;
    maxEdgeError: number;
}>({
    vertexCount: 0,
    polyCount: 0,
    maxVerticesPerPoly: 0,
    bounds: [0, 0, 0, 0, 0, 0],
    width: 0,
    height: 0,
    cellSize: 0,
    cellHeight: 0,
    borderSize: 0,
    maxEdgeError: 0,
}).setStorage('table');

export const MeshVertex = trait({
    /** x, y and z */
    position: i32([0, 0, 0]),
    isOnBorder: u8(0),
    /** 1 plus the next vertex in the same `VertexBucket`, or 0 */
    next: i32(0),
}).setStorage('table');

/** Finds vertices by position. */
export const VertexBucket = trait({
    /** 1 plus the first vertex in it, or 0 */
    first: i32(0),
}).setStorage('table');

export const MeshPoly = trait({
    region: u16(0),
    area: u8(0),
    flags: i32(0),
}).setStorage('table');

/** The vertices of the polygons: `maxVerticesPerPoly` for every one, and the ones it doesn't use are `NO_VERTEX`. */
export const MeshPolyVertex = trait({
    vertex: i32(0),
}).setStorage('table');

/** A corner of the polygon that is being triangulated. */
export const Corner = trait({
    /** x and z, whole numbers as floating-point numbers: the triangulation multiplies their differences, which V8 does with those */
    position: f64([0, 0]),
    /** its index in the polygon */
    index: i32(0),
    /** whether the triangle with the corners next to it is inside the polygon */
    isEar: u8(0),
}).setStorage('table');

/** A triangle of the polygon that is being triangulated. */
export const Triangle = trait({
    corners: i32([0, 0, 0]),
}).setStorage('table');

/** A polygon while the triangles of a contour are merged. */
export const MergePoly = trait({
    vertexCount: i32(0),
}).setStorage('table');

/** The vertices of each `MergePoly`, like `MeshPolyVertex`. */
export const MergePolyVertex = trait({
    vertex: i32(0),
    /** the vertices of the polygon that two others are merged into */
    merged: i32(0),
}).setStorage('table');

/** Two polygons that can be merged along an edge. */
export const Merge = trait({
    lengthSqr: f64(0),
    a: i32(0),
    b: i32(0),
    /** the shared edge in each of them */
    edgeA: i32(0),
    edgeB: i32(0),
}).setStorage('table');

// --- height detail ---

/** Triangle meshes with the height detail of each `MeshPoly`. */
export const PolyMeshDetail = trait({
    vertexCount: 0,
    triangleCount: 0,
}).setStorage('table');

/** The mesh of the `MeshPoly` with the same index. */
export const DetailMesh = trait({
    /** the first `DetailVertex`, how many there are, the first `DetailTriangle` and how many there are */
    range: i32([0, 0, 0, 0]),
}).setStorage('table');

/** The vertices of each mesh start with those of the polygon. */
export const DetailVertex = trait({
    /** in world space */
    position: f64([0, 0, 0]),
}).setStorage('table');

export const DetailTriangle = trait({
    /** three vertices of its mesh, and the edge flags */
    corners: u8([0, 0, 0, 0]),
}).setStorage('table');

/** The cells around the polygon that gets its detail. There is one of these. */
export const HeightPatch = trait({
    /** the first cell in the grid */
    x: i32(0),
    z: i32(0),
    width: i32(0),
    height: i32(0),
}).setStorage('table');

/**
 * A cell of the patch. There is one more on every side of it, and those are never `UNSET_HEIGHT`, so that spreading the heights
 * stops there.
 */
export const PatchCell = trait({
    height: u16(0),
}).setStorage('table');

/** Where to continue filling in the patch from. */
export const HeightSeed = trait({
    /** a `PatchCell` */
    cell: i32(0),
    /** an `OpenSpan` */
    span: i32(0),
}).setStorage('table');

/** The mesh of the polygon that gets its detail. There is one of these. */
export const DetailDraft = trait({
    pointCount: i32(0),
    outlineCount: i32(0),
    triangleCount: i32(0),
    edgeCount: i32(0),
}).setStorage('table');

/** A vertex of the mesh, starting with the corners of the polygon. */
export const DetailPoint = trait({
    /** from the minimum of the bounds, in world units */
    position: f64([0, 0, 0]),
    /** the next point on the outline, or -1 */
    after: i32(0),
}).setStorage('table');

/** The corners of the polygon and the points on its edges, in order. */
export const OutlinePoint = trait({
    /** a `DetailPoint` */
    point: i32(0),
}).setStorage('table');

/** A triangle of the mesh. */
export const DraftTriangle = trait({
    /** three of `DetailPoint`, and the edge flags */
    corners: i32([0, 0, 0, 0]),
    /** What it takes to find the height at a position: the first corner, and the ways to the third and to the second one. */
    corner: f64([0, 0, 0]),
    toThird: f64([0, 0, 0]),
    toSecond: f64([0, 0, 0]),
    /** the dot products of those ways, and the inverse of the denominator */
    dots: f64([0, 0, 0, 0]),
}).setStorage('table');

/** An edge while the mesh is triangulated. */
export const DraftEdge = trait({
    a: i32(0),
    b: i32(0),
    /** the triangles on both sides */
    left: i32(0),
    right: i32(0),
}).setStorage('table');

/** A height sample inside of the polygon. */
export const HeightSample = trait({
    position: f64([0, 0, 0]),
}).setStorage('table');

/** A height sample on an edge of the polygon. */
export const EdgeSample = trait({
    position: f64([0, 0, 0]),
    /** the samples that are needed, in order */
    kept: i32(0),
}).setStorage('table');

// --- tiles ---

/** Finds polygon edges by their lower vertex. There is one for every vertex. */
export const VertexEdges = trait({
    /** 1 plus the first `PolyEdge` that goes from it to a higher one, or 0 */
    first: i32(0),
}).setStorage('table');

/** An edge of a polygon while its neighbour is looked for. */
export const PolyEdge = trait({
    /**
     * The higher vertex, 1 plus the next edge from the same lower vertex or 0, the polygon, and whether its neighbour was
     * found. They are next to each other because a search reads all of them of one edge after the other.
     */
    edge: i32([0, 0, 0, 0]),
}).setStorage('table');

// --- logs ---

/** Something that went wrong in a build. */
export const BuildLog = trait<{ level: 'info' | 'warning' | 'error'; message: string }>({
    level: 'info',
    message: '',
}).setStorage('table');

/** How long a part of a build took. */
export const BuildTime = trait({ name: '', ms: 0 }).setStorage('table');
