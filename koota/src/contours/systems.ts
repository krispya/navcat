import { system } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { CompactHeightfield, OpenCells, OpenSpans } from '../compact-heightfield/traits';
import { BORDER_REGION } from '../regions/config';
import { Partition, SpanRegions } from '../regions/traits';
import { type int, maxInt } from '../shared/integers';
import { reserve } from '../shared/tables';
import { joinHoles } from './holes';
import { copyVertices, removeBorder, removeDuplicates, simplifyContour } from './simplify';
import { ContourSet, Contours, ContourVertices, OutlineVertices, RawVertices, SpanEdges } from './traits';
import { AREA_BORDER, BORDER_VERTEX, VERTEX, VERTEX_ACROSS } from './vertices';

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
        const { width, height, bounds: b, cellSize, cellHeight } = world.get(CompactHeightfield)!;
        const { borderSize } = world.get(Partition)!;
        const { first: cells } = world.get(OpenCells)!.columns;
        const {
            count: spanCount,
            columns: { y, area: areas, neighbours },
        } = world.get(OpenSpans)!;
        const { region: regions } = world.get(SpanRegions)!.columns;
        reserve(world.get(SpanEdges)!, spanCount);
        const { marked: edges } = world.get(SpanEdges)!.columns;
        for (let z = 0; z < height; z++) markEdges(cells[z * width], cells[(z + 1) * width]);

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
                columns.region[contour] = regions[i];
                columns.area[contour] = areas[i];
                rawEnd += rawCount;
            }
        }
        joinHoles(world);

        const padding = borderSize * cellSize;
        world.set(ContourSet, {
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
            if (!isConnected) buildLogActions(world).warn(`walkContour: a neighbour of (${x}, ${z}) is not connected`);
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
