import { system, type World } from 'koota';
import { type int, maxInt } from '../shared/integers';
import { reserve } from '../shared/tables';
import { BORDER_REGION } from './common';
import { logError, warn } from './logs';
import { crosses, isInCorner, next, previous } from './planar';
import {
    Cells,
    CompactHeightfield,
    ContourSet,
    Contours,
    ContourVertices,
    OpenSpans,
    OutlineVertices,
    RawVertices,
    SpanScratch,
} from './traits';

/** Integers per vertex of a contour: x, y and z in voxels, and what is across the edge that starts there. */
export const VERTEX = 4;
const VERTEX_ACROSS = 3;
/** the region across the edge, in `VERTEX_ACROSS` */
const REGION_MASK = 0xffff;
/** marks a vertex on the border of the tile */
export const BORDER_VERTEX = 0x10000;
/** marks an edge between two areas */
const AREA_BORDER = 0x20000;

/** Longer contours are cut off. */
const MAX_STEPS = 40000;

/** Which edges are split when they are longer than the maximum edge length. */
export type ContourTessellation = { wallEdges: boolean; areaEdges: boolean };

/**
 * Traces the outlines of the regions.
 *
 * `maxSimplificationError` is how far a simplified edge may be from the original one, and `maxEdgeLength` splits longer edges
 * unless it is 0. Both are in voxels.
 */
export const buildContours = system(
    (
        world,
        maxSimplificationError: number,
        maxEdgeLength: number,
        tessellation: ContourTessellation = { wallEdges: true, areaEdges: false },
    ) => {
        const { width, height, borderSize, bounds: b, cellSize, cellHeight } = world.get(CompactHeightfield)!;
        const { open: cells } = world.get(Cells)!.columns;
        const spans = world.get(OpenSpans)!.columns;
        const { y, region: regions, area: areas, neighbours } = spans;
        const { edges } = world.get(SpanScratch)!.columns;
        for (let z = 0; z < height; z++) markEdges(cells[z * width], cells[(z + 1) * width]);

        world.add(RawVertices, OutlineVertices, ContourVertices, Contours);
        const rawVertices = world.get(RawVertices)!;
        const outlineVertices = world.get(OutlineVertices)!;
        const contourVertices = world.get(ContourVertices)!;
        const contours = world.get(Contours)!;
        contourVertices.resize(0);
        contours.resize(0);
        const { wallEdges, areaEdges } = tessellation;
        let rawEnd = 0;
        for (let z = 0; z < height; z++) {
            const rowEnd = cells[(z + 1) * width];
            // Tracing a contour clears its edges.
            let i = findEdge(cells[z * width], rowEnd);
            for (let x = 0; i < rowEnd; i = findEdge(i + 1, rowEnd)) {
                while (cells[x + z * width + 1] <= i) x++;
                // Space for the longest contour, which the table keeps: new rows are filled with the defaults first. The loops get
                // the whole column and where the contour starts in it, because a view of its part would be a new object every time.
                reserve(rawVertices, rawEnd + MAX_STEPS);
                const raw = rawVertices.columns.point;
                const rawStart = rawEnd * VERTEX;
                const rawCount = walkContour(x, z, i, raw, rawStart);
                // An outline has every vertex at most once, and the first one again at its end.
                reserve(outlineVertices, rawCount + 2);
                const { index: outline, pending } = outlineVertices.columns;
                let count = simplifyContour(
                    raw,
                    rawStart,
                    rawCount,
                    outline,
                    pending,
                    maxSimplificationError,
                    maxEdgeLength,
                    wallEdges,
                    areaEdges,
                );
                count = removeDuplicates(raw, rawStart, outline, count);
                if (count < 3) continue;
                const start = contourVertices.count;
                contourVertices.resize(start + count);
                const vertices = contourVertices.columns.point;
                copyVertices(raw, rawStart, rawCount, outline, count, vertices, start * VERTEX, borderSize);
                removeBorder(raw, rawStart, rawCount, borderSize);
                const contour = contours.count;
                contours.resize(contour + 1);
                const { columns } = contours;
                columns.start[contour] = start;
                columns.count[contour] = count;
                columns.rawStart[contour] = rawEnd;
                columns.rawCount[contour] = rawCount;
                columns.region[contour] = spans.region[i];
                columns.area[contour] = spans.area[i];
                rawEnd += rawCount;
            }
        }
        joinHoles(world);

        const padding = borderSize * cellSize;
        world.upsert(ContourSet, {
            bounds: borderSize > 0 ? [b[0] + padding, b[1], b[2] + padding, b[3] - padding, b[4], b[5] - padding] : [...b],
            cellSize,
            cellHeight,
            width: width - borderSize * 2,
            height: height - borderSize * 2,
            borderSize,
            maxError: maxSimplificationError,
        });

        /**
         * Marks the edges between regions for the spans from `start` to `end`, with a bit per direction. Spans that are a
         * region of their own get none.
         */
        function markEdges(start: int, end: int) {
            for (let i = start; i < end; i++) {
                const region = regions[i];
                const mask =
                    +(regions[neighbours[i << 2]] !== region) |
                    (+(regions[neighbours[(i << 2) + 1]] !== region) << 1) |
                    (+(regions[neighbours[(i << 2) + 2]] !== region) << 2) |
                    (+(regions[neighbours[(i << 2) + 3]] !== region) << 3);
                // Without branches, because most spans have a region and few have edges: all ones unless this span is skipped.
                const keep = -(+(region !== 0) & +((region & BORDER_REGION) === 0) & +(mask !== 0xf));
                edges[i] = mask & keep;
            }
        }

        /** The first span from `start` with a marked edge, or `end`. */
        function findEdge(start: int, end: int): number {
            let i = start;
            // Four spans per step while none of them has an edge, because most have none: V8 doesn't unroll a loop itself.
            while (i + 4 <= end && (edges[i] | edges[i + 1] | edges[i + 2] | edges[i + 3]) === 0) i += 4;
            while (i < end && edges[i] === 0) i++;
            return i;
        }

        /**
         * Follows the marked edges around the contour that starts at a span, and clears them. Its vertices go to `vertices`,
         * from the place `first` on. Returns how many it has.
         */
        function walkContour(x: int, z: int, start: int, vertices: Int32Array, first: int): number {
            const area = areas[start];
            const startDir = 31 - Math.clz32(edges[start] & -edges[start]);
            let end: int = first;
            // To find out whether the walk goes around in circles, it is compared with an earlier step (Brent's algorithm).
            let earlier: int = -1;
            let steps: int = 0;
            let limit: int = 8;
            let i: int = start;
            let dir: int = startDir;
            let isConnected = true;
            // V8 looks up the memory of an array where a loop reads or writes it first. That is at every step, unless it was
            // before the loop.
            vertices[first] = 0;
            for (let step = 1; step < MAX_STEPS; step++) {
                const n = neighbours[i * 4 + dir];
                const marked = edges[i];
                const bit = 1 << dir;
                if ((marked & bit) !== 0) {
                    // The spans around the corner at the end of the edge: this one, and going around clockwise.
                    const nextDir = (dir + 1) & 3;
                    const c = neighbours[i * 4 + nextDir];
                    const d = neighbours[c * 4 + dir];
                    const e = neighbours[n * 4 + nextDir];
                    // `d` unless it is 0, and then `e`. Which one is hard to predict, so this doesn't branch on it.
                    const opposite = d | (e & -+(d === 0));
                    const cornerY = maxInt(maxInt(maxInt(y[i], y[n]), maxInt(y[c], y[e])), y[d]);
                    const isAreaBorder = +(n !== 0) & +(areas[n] !== area);
                    let across = regions[n] | (-isAreaBorder & AREA_BORDER);
                    if (isBorderVertex(i, n, opposite, c)) across |= BORDER_VERTEX;

                    // The corner is one further along x for the directions 1 and 2, and along z for 0 and 1.
                    vertices[end] = x + (((dir + 1) >> 1) & 1);
                    vertices[end + 1] = cornerY;
                    vertices[end + 2] = z + ((dir >> 1) ^ 1);
                    vertices[end + VERTEX_ACROSS] = across;
                    end += VERTEX;

                    edges[i] = marked & ~bit;
                    dir = nextDir; // rotate clockwise
                    earlier = -1;
                    steps = 0;
                    limit = 8;
                } else {
                    // The warning comes after the loop: V8 looks up the arrays again at every step of a loop that calls.
                    isConnected = n !== 0;
                    if (!isConnected) break;
                    // The same as `DIR_X[dir]` and `DIR_Z[dir]`: -1, 0, 1, 0 and 0, 1, 0, -1.
                    x = (x + ((dir - 1) & -(~dir & 1))) | 0;
                    z = (z + ((2 - dir) & -(dir & 1))) | 0;
                    i = n;
                    dir = (dir + 3) & 3; // rotate counter-clockwise
                }
                // Where floors overlap, spans can be connected in only one direction, and the walk can miss the start. Without
                // edges to clear it goes around in circles from there on.
                if (i === start && dir === startDir) break;
                const position = (i * 4 + dir) | 0;
                if (position === earlier) break;
                steps = (steps + 1) | 0;
                if (steps === limit) {
                    earlier = position;
                    steps = 0;
                    limit = (limit * 2) | 0;
                }
            }
            if (!isConnected) warn(world, `walkContour: a neighbour of (${x}, ${z}) is not connected`);
            return (end - first) / VERTEX;
        }

        /**
         * Whether the corner between four spans is on the border of the tile between two regions, in which case it is removed
         * later: two border spans of the same region in a row, followed by two of the same area inside the tile.
         */
        function isBorderVertex(a: int, b: int, c: int, d: int): boolean {
            if (((regions[a] | regions[b] | regions[c] | regions[d]) & BORDER_REGION) === 0) return false;
            // Region and area, so that vertices between two areas are kept.
            const p = regions[a] | (areas[a] << 16);
            const q = regions[b] | (areas[b] << 16);
            const r = regions[c] | (areas[c] << 16);
            const s = regions[d] | (areas[d] << 16);
            if (p === 0 || q === 0 || r === 0 || s === 0) return false;
            return isBorderPair(p, q, r, s) || isBorderPair(q, r, s, p) || isBorderPair(r, s, p, q) || isBorderPair(s, p, q, r);
        }
    },
);

/** Whether the first two of the codes around a corner are border spans of one region, and the others inside with the same area. */
function isBorderPair(first: number, second: number, third: number, fourth: number): boolean {
    return (
        (first & BORDER_REGION) !== 0 &&
        first === second &&
        ((third | fourth) & BORDER_REGION) === 0 &&
        third >> 16 === fourth >> 16
    );
}

/**
 * Finds the vertices that are needed for an outline close enough to the original one, as indices of those. The original ones
 * are in `vertices` from the place `first` on. Returns how many the outline has.
 */
function simplifyContour(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    pending: Int32Array,
    maxError: number,
    maxEdgeLength: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    const end = first + count * VERTEX;
    // Keep the vertices where the region or the area across the edge changes.
    let length = 0;
    let regions = 0;
    for (let v = first; v < end; v += VERTEX) regions |= vertices[v + VERTEX_ACROSS];
    if ((regions & REGION_MASK) !== 0) {
        let across = vertices[first + VERTEX_ACROSS];
        for (let i = 0; i < count; i++) {
            const after = vertices[first + next(i, count) * VERTEX + VERTEX_ACROSS];
            // Written for every vertex and kept for few, because a branch on that is hard to predict.
            outline[length] = i;
            length += +(((across ^ after) & (REGION_MASK | AREA_BORDER)) !== 0);
            across = after;
        }
    }
    if (length === 0) {
        // Start with the lower left and upper right corners.
        let lower = 0;
        let upper = 0;
        for (let i = 1; i < count; i++) {
            if (isBefore(vertices, first + i * VERTEX, first + lower * VERTEX)) lower = i;
            if (isBefore(vertices, first + upper * VERTEX, first + i * VERTEX)) upper = i;
        }
        outline[length++] = lower;
        outline[length++] = upper;
    }

    // Add vertices until every one of the original ones is close enough.
    length = refine(vertices, first, count, outline, length, pending, false, maxError * maxError, wallEdges, areaEdges);
    if (maxEdgeLength === 0 || !(wallEdges || areaEdges)) return length;
    // Split long edges.
    return refine(vertices, first, count, outline, length, pending, true, maxEdgeLength * maxEdgeLength, wallEdges, areaEdges);
}

/** Whether the vertex at `a` in an array comes before the one at `b` when sorted by x, then z. */
function isBefore(vertices: Int32Array, a: int, b: int): boolean {
    const dx = vertices[b] - vertices[a];
    return dx > 0 || (dx === 0 && vertices[b + 2] > vertices[a + 2]);
}

/**
 * Splits the edges of an outline until none has to be: the long ones in the middle with `isForLength`, where `limit` is the
 * longest that an edge can be, squared. Otherwise at the vertex that is the furthest from the edge, where it is the furthest
 * that a vertex can be, squared. Returns the new number of vertices.
 */
function refine(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    length: int,
    pending: Int32Array,
    isForLength: boolean,
    limit: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    let a = outline[0];
    let left = 0;
    pending[left++] = a;
    for (let k = length - 1; k > 0; k--) pending[left++] = outline[k];
    length = 1;
    while (true) {
        const b = pending[left - 1];
        const middle = isForLength
            ? findMiddle(vertices, first, count, a, b, limit, wallEdges, areaEdges)
            : findFurthest(vertices, first, count, a, b, limit);
        if (middle >= 0) {
            pending[left++] = middle;
            continue;
        }
        if (--left === 0) return length;
        outline[length++] = b;
        a = b;
    }
}

/**
 * The vertex between `a` and `b` that is the furthest from the edge between them, or -1 when all of them are close enough, or
 * when the edge is not to be simplified. The first of several with the same distance wins.
 */
function findFurthest(vertices: Int32Array, first: int, count: int, a: int, b: int, maxDistanceSqr: number): number {
    // Go along the edge in the same direction as for the contour on the other side, to get the same result. Which direction
    // that is is hard to predict, so `a` and `b` are swapped without a branch.
    const isForward = +isBefore(vertices, first + a * VERTEX, first + b * VERTEX);
    const swapped = (a ^ b) & (isForward - 1);
    const from = first + (a ^ swapped) * VERTEX;
    const to = first + (b ^ swapped) * VERTEX;
    const step = isForward * (VERTEX * 2) - VERTEX;
    const end = first + count * VERTEX;
    let i = from + step;
    if (i === end) i = first;
    else if (i < first) i = end - VERTEX;
    // Only simplify edges next to walls or between areas.
    const across = vertices[i + VERTEX_ACROSS];
    if ((across & REGION_MASK) !== 0 && (across & AREA_BORDER) === 0) return -1;

    const x = vertices[from];
    const z = vertices[from + 2];
    const dx = vertices[to] - x;
    const dz = vertices[to + 2] - z;
    const lengthSqr = dx * dx + dz * dz;
    const divisor = lengthSqr > 0 ? lengthSqr : 1;
    let furthest = -1;
    // With the `+`, V8 knows that this is a number from the start, and keeps it as one. Otherwise every new maximum becomes
    // an object.
    let max = +maxDistanceSqr;
    // `a` and `b` can be the same vertex, when the outline has only one.
    while (i !== to) {
        const px = vertices[i];
        const pz = vertices[i + 2];
        const t = Math.max(0, Math.min(1, (dx * (px - x) + dz * (pz - z)) / divisor));
        const ex = x + t * dx - px;
        const ez = z + t * dz - pz;
        const distance = ex * ex + ez * ez;
        if (distance > max) {
            max = distance;
            furthest = i;
        }
        i += step;
        if (i === end) i = first;
        else if (i < first) i = end - VERTEX;
    }
    return furthest === -1 ? -1 : (furthest - first) / VERTEX;
}

/** The vertex in the middle between `a` and `b`, when the edge between them is too long and one of those to split. Or -1. */
function findMiddle(
    vertices: Int32Array,
    first: int,
    count: int,
    a: int,
    b: int,
    maxLengthSqr: number,
    wallEdges: boolean,
    areaEdges: boolean,
): number {
    const across = vertices[first + next(a, count) * VERTEX + VERTEX_ACROSS];
    if (!(wallEdges && (across & REGION_MASK) === 0) && !(areaEdges && (across & AREA_BORDER) !== 0)) return -1;
    const dx = vertices[first + b * VERTEX] - vertices[first + a * VERTEX];
    const dz = vertices[first + b * VERTEX + 2] - vertices[first + a * VERTEX + 2];
    const steps = b < a ? b + count - a : b - a;
    if (dx * dx + dz * dz <= maxLengthSqr || steps <= 1) return -1;
    // Round in the same direction as for the contour on the other side.
    const isForward = isBefore(vertices, first + a * VERTEX, first + b * VERTEX);
    return (a + ((isForward ? steps : steps + 1) >> 1)) % count;
}

/**
 * Removes vertices in the same place as the next one, which would confuse the triangulation. Returns the new number of vertices.
 */
function removeDuplicates(vertices: Int32Array, first: int, outline: Int32Array, length: int): number {
    for (let k = length - 1; k >= 0; k--) {
        const a = first + outline[k] * VERTEX;
        const b = first + outline[next(k, length)] * VERTEX;
        if (vertices[a] !== vertices[b] || vertices[a + 2] !== vertices[b + 2]) continue;
        outline.copyWithin(k, k + 1, length);
        length--;
    }
    return length;
}

/** Copies the vertices of an outline to `result`, from the place `start` on, without the border of the tile. */
function copyVertices(
    vertices: Int32Array,
    first: int,
    count: int,
    outline: Int32Array,
    length: int,
    result: Int32Array,
    start: int,
    borderSize: int,
) {
    for (let k = 0; k < length; k++) {
        const vertex = outline[k];
        const at = first + vertex * VERTEX;
        const after = first + next(vertex, count) * VERTEX;
        const to = start + k * VERTEX;
        result[to] = vertices[at] - borderSize;
        result[to + 1] = vertices[at + 1];
        result[to + 2] = vertices[at + 2] - borderSize;
        // Whether it is on the border comes from the vertex itself, and what is across the edge from the one after it.
        result[to + VERTEX_ACROSS] =
            (vertices[after + VERTEX_ACROSS] & (REGION_MASK | AREA_BORDER)) | (vertices[at + VERTEX_ACROSS] & BORDER_VERTEX);
    }
}

/** Moves `count` vertices from the place `first` on, so that they are without the border of the tile. */
function removeBorder(vertices: Int32Array, first: int, count: int, borderSize: int) {
    const end = first + count * VERTEX;
    for (let v = first; v < end; v += VERTEX) {
        vertices[v] -= borderSize;
        vertices[v + 2] -= borderSize;
    }
}

/** Twice the signed area. Holes are wound the other way around, and have a negative area. */
function getSignedArea(vertices: Int32Array, start: number, end: number): number {
    let area = 0;
    let before = end - VERTEX;
    for (let i = start; i < end; i += VERTEX) {
        area += vertices[i] * vertices[before + 2] - vertices[before] * vertices[i + 2];
        before = i;
    }
    return area;
}

/** The vertices of a contour, as a view of the column. */
function getVertices(world: World, contour: number): Int32Array {
    const { start, count } = world.get(Contours)!.columns;
    const { point } = world.get(ContourVertices)!.columns;
    return point.subarray(start[contour] * VERTEX, (start[contour] + count[contour]) * VERTEX);
}

type Hole = { contour: number; x: number; z: number; leftmost: number };

/** Joins the holes of each region to its outline. What is joined gets new vertices. */
function joinHoles(world: World) {
    const { count: contourCount, columns } = world.get(Contours)!;
    const { start: starts, count: counts, region: regions } = columns;
    const { point } = world.get(ContourVertices)!.columns;
    const isHole: boolean[] = [];
    for (let contour = 0; contour < contourCount; contour++) {
        const start = starts[contour] * VERTEX;
        isHole.push(getSignedArea(point, start, start + counts[contour] * VERTEX) < -1);
    }
    if (!isHole.includes(true)) return;

    const outlines = new Map<number, number>();
    const holesByRegion = new Map<number, Hole[]>();
    for (let contour = 0; contour < contourCount; contour++) {
        const region = regions[contour];
        if (!isHole[contour]) {
            if (outlines.has(region)) logError(world, `buildContours: region ${region} has several outlines`);
            outlines.set(region, contour);
            continue;
        }
        const vertices = getVertices(world, contour);
        let leftmost = 0;
        for (let v = 1; v < vertices.length / VERTEX; v++) {
            if (isBefore(vertices, v * VERTEX, leftmost * VERTEX)) leftmost = v;
        }
        const holes = holesByRegion.get(region) ?? [];
        holesByRegion.set(region, holes);
        holes.push({ contour, x: vertices[leftmost * VERTEX], z: vertices[leftmost * VERTEX + 2], leftmost });
    }

    for (const [region, holes] of holesByRegion) {
        const outline = outlines.get(region);
        // This can happen when the simplified contour overlaps itself.
        if (outline !== undefined) joinRegionHoles(world, outline, holes);
        else logError(world, `buildContours: region ${region} has no outline, the simplification is likely too aggressive`);
    }
}

function joinRegionHoles(world: World, outline: number, holes: Hole[]) {
    const contours = world.get(Contours)!.columns;
    const vertices = world.get(ContourVertices)!;
    holes.sort((a, b) => a.x - b.x || a.z - b.z);
    for (let h = 0; h < holes.length; h++) {
        const hole = holes[h].contour;
        const count = contours.count[hole];
        let vertex = holes[h].leftmost;
        let end = -1;
        const corners = getVertices(world, hole);
        for (let tries = 0; tries < count && end === -1; tries++) {
            if (tries > 0) vertex = next(vertex, count);
            end = findDiagonal(world, outline, holes, h, corners[vertex * VERTEX], corners[vertex * VERTEX + 2]);
        }
        if (end === -1) {
            warn(world, 'joinHoles: found no way to join a hole to the outline');
            continue;
        }

        // Go around the outline, cross over to the hole, go around it, and return.
        const joinedCount = contours.count[outline] + count + 2;
        const joinedStart = vertices.count;
        vertices.resize(joinedStart + joinedCount);
        const a = getVertices(world, outline);
        const b = getVertices(world, hole);
        const joined = vertices.columns.point.subarray(joinedStart * VERTEX);
        joined.set(a.subarray(end * VERTEX), 0);
        joined.set(a.subarray(0, (end + 1) * VERTEX), a.length - end * VERTEX);
        const start = a.length + VERTEX;
        joined.set(b.subarray(vertex * VERTEX), start);
        joined.set(b.subarray(0, (vertex + 1) * VERTEX), start + b.length - vertex * VERTEX);
        contours.start[outline] = joinedStart;
        contours.count[outline] = joinedCount;
        contours.count[hole] = 0;
    }
}

/**
 * The outline vertex with the shortest way to a vertex of a hole that doesn't cross the outline or a remaining hole, or -1.
 */
function findDiagonal(world: World, contour: number, holes: Hole[], h: number, x: number, z: number): number {
    // Diagonals can only end at vertices that face the vertex of the hole.
    const outline = getVertices(world, contour);
    const ends: { vertex: number; distance: number }[] = [];
    const count = outline.length / VERTEX;
    for (let j = 0; j < count; j++) {
        const u = previous(j, count) * VERTEX;
        const v = j * VERTEX;
        const w = next(j, count) * VERTEX;
        if (!isInCorner(outline[u], outline[u + 2], outline[v], outline[v + 2], outline[w], outline[w + 2], x, z, true)) continue;
        ends.push({ vertex: j, distance: (outline[v] - x) ** 2 + (outline[v + 2] - z) ** 2 });
    }
    // An exchange sort that only goes on until a diagonal is found. The order of the ones with the same length matters.
    for (let a = 0; a < ends.length; a++) {
        for (let b = a + 1; b < ends.length; b++) {
            if (ends[a].distance > ends[b].distance) [ends[a], ends[b]] = [ends[b], ends[a]];
        }
        const j = ends[a].vertex;
        const px = outline[j * VERTEX];
        const pz = outline[j * VERTEX + 2];
        if (crossesContour(outline, px, pz, x, z, j)) continue;
        let isBlocked = false;
        for (let k = h; k < holes.length && !isBlocked; k++) {
            isBlocked = crossesContour(getVertices(world, holes[k].contour), px, pz, x, z, -1);
        }
        if (!isBlocked) return j;
    }
    return -1;
}

/** Whether a segment crosses a contour, leaving out the edges at vertex `skip` and those that share an end point. */
function crossesContour(vertices: Int32Array, ax: number, az: number, bx: number, bz: number, skip: number): boolean {
    let j = vertices.length - VERTEX;
    for (let i = 0; i < vertices.length; i += VERTEX) {
        const cx = vertices[j];
        const cz = vertices[j + 2];
        const dx = vertices[i];
        const dz = vertices[i + 2];
        const isSkipped = j === skip * VERTEX || i === skip * VERTEX;
        j = i;
        if (isSkipped || !crosses(ax, az, bx, bz, cx, cz, dx, dz)) continue;
        if ((ax !== cx || az !== cz) && (bx !== cx || bz !== cz) && (ax !== dx || az !== dz) && (bx !== dx || bz !== dz))
            return true;
    }
    return false;
}
