import type { World } from 'koota';
import { DETAIL_EDGE_BOUNDARY } from '../nav-mesh/tile';
import { distanceToSegmentSqr } from '../shared/geometry';
import type { int } from '../shared/integers';
import { overTables, reserve } from '../shared/tables';
import { DELAUNAY_TRAITS, delaunay, EDGES_PER_POINT } from './delaunay';
import { heightPatch, PATCH_TRAITS, type PatchSource } from './height-patch';
import { warn } from './logs';
import { next, previous } from './planar';
import { countVertices } from './poly-mesh';
import {
    CompactHeightfield,
    DetailDraft,
    DetailMeshes,
    DetailPoints,
    DetailTriangles,
    DetailVertices,
    DraftEdges,
    DraftTriangles,
    EdgeSamples,
    HeightPatch,
    HeightSamples,
    HeightSeeds,
    MeshPolys,
    MeshPolyVertices,
    MeshVertices,
    OutlinePoints,
    PatchCells,
    PolyMesh,
} from './traits';

const MAX_VERTICES = 127;
const MAX_TRIANGLES = 255;
const MAX_VERTICES_PER_EDGE = 32;
/** Rows for the draft of a mesh. A triangulation has fewer than two triangles per edge. */
const MAX_POINTS = 256;
const MAX_EDGES = MAX_VERTICES * EDGES_PER_POINT + 1;

type DetailSettings = PatchSource & {
    sampleDistance: number;
    sampleMaxError: number;
    cellSize: number;
    /** 1 / `cellSize`, which every height sample needs */
    inverseCellSize: number;
    cellHeight: number;
    searchRadius: number;
};

/**
 * Adds height detail to the polygons, so that their surface follows the heightfield.
 *
 * Heights are sampled every `sampleDistance` world units, and vertices are added until the surface is within `sampleMaxError`
 * of the samples. With a distance of 0 the polygons are only triangulated.
 */
export function buildPolyMeshDetail(world: World, sampleDistance: number, sampleMaxError: number) {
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
    world.add(DetailMeshes, DetailVertices, DetailTriangles);
    const detailVertices = world.get(DetailVertices)!;
    const detailTriangles = world.get(DetailTriangles)!;
    detailVertices.resize(0);
    detailTriangles.resize(0);
    world.get(DetailMeshes)!.resize(polyCount);

    const { fillPatch } = heightPatch(world);
    const { buildDraft } = detailLoops(world);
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
        fillPatch(start, corners, regions[poly], settings);
        buildDraft(start, corners, settings);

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
}

/** Makes space for what it takes to build the mesh of one polygon, for the largest one. */
function reserveDraft(world: World, { sampleDistance, cellSize }: DetailSettings) {
    const { maxVerticesPerPoly } = world.get(PolyMesh)!;
    const { count: polyCount } = world.get(MeshPolys)!;
    const { vertex: polys } = world.get(MeshPolyVertices)!.columns;
    const { position: vertices } = world.get(MeshVertices)!.columns;
    let cells = 0;
    let samples = 0;
    for (let poly = 0; poly < polyCount; poly++) {
        const start = poly * maxVerticesPerPoly;
        const end = start + countVertices(polys, start, maxVerticesPerPoly);
        let minX = Number.POSITIVE_INFINITY;
        let maxX = 0;
        let minZ = Number.POSITIVE_INFINITY;
        let maxZ = 0;
        for (let i = start; i < end; i++) {
            const v = polys[i] * 3;
            minX = Math.min(minX, vertices[v]);
            maxX = Math.max(maxX, vertices[v]);
            minZ = Math.min(minZ, vertices[v + 2]);
            maxZ = Math.max(maxZ, vertices[v + 2]);
        }
        // A cell more on every side of the polygon, and one more around those.
        cells = Math.max(cells, (maxX - minX + 5) * (maxZ - minZ + 5));
        if (sampleDistance === 0) continue;
        const scale = cellSize / sampleDistance;
        samples = Math.max(samples, (Math.ceil((maxX - minX) * scale) + 2) * (Math.ceil((maxZ - minZ) * scale) + 2));
    }
    world.add(HeightPatch, PatchCells, HeightSeeds, HeightSamples, EdgeSamples);
    world.add(DetailDraft, DetailPoints, OutlinePoints, DraftEdges, DraftTriangles);
    reserve(world.get(PatchCells)!, Math.max(1024, cells));
    reserve(world.get(HeightSeeds)!, Math.max(1024, cells));
    reserve(world.get(HeightSamples)!, Math.max(1024, samples));
    world.get(HeightPatch)!.resize(1);
    world.get(DetailDraft)!.resize(1);
    world.get(DetailPoints)!.resize(MAX_POINTS);
    world.get(OutlinePoints)!.resize(MAX_POINTS);
    world.get(DraftEdges)!.resize(MAX_EDGES);
    world.get(DraftTriangles)!.resize(MAX_EDGES * 2);
    world.get(EdgeSamples)!.resize(MAX_VERTICES_PER_EDGE + 1);
}

const DETAIL_TRAITS = [...PATCH_TRAITS, ...DELAUNAY_TRAITS, HeightSamples, EdgeSamples] as const;

const detailLoops = overTables(
    DETAIL_TRAITS,
    (
        _cells,
        _spans,
        { position: vertices },
        { vertex: polys },
        _patch,
        _patchCells,
        _seeds,
        { position: points, after },
        { point: outline },
        _edges,
        { corners: triangles, corner: faceCorners, toThird, toSecond, dots },
        { pointCount: pointCounts, outlineCount: outlineCounts, triangleCount: triangleCounts },
        { position: samples },
        { position: edge, kept },
        world: World,
    ) => {
        const { heightAt } = heightPatch(world);
        const { triangulatePoints } = delaunay(world);

        /** Triangulates the polygon that has `count` vertices from `start` on. */
        function buildDraft(start: int, count: int, settings: DetailSettings) {
            const { sampleDistance, cellSize, cellHeight } = settings;
            for (let i = 0; i < count; i++) {
                const v = polys[start + i] * 3;
                points[i * 3] = vertices[v] * cellSize;
                points[i * 3 + 1] = vertices[v + 1] * cellHeight;
                points[i * 3 + 2] = vertices[v + 2] * cellSize;
            }
            pointCounts[0] = count;
            outlineCounts[0] = 0;
            for (let i = 0; i < count; i++) {
                const j = previous(i, count);
                outline[outlineCounts[0]++] = j;
                if (sampleDistance > 0) sampleEdge(j, i, settings);
            }

            triangleCounts[0] = 0;
            triangulateOutline(count);
            // Don't add samples inside of slivers and small polygons.
            if (sampleDistance > 0 && getMinExtent(points, count) >= sampleDistance * 2) {
                addSamples(sampleInside(count, settings), settings.sampleMaxError);
                if (triangleCounts[0] > MAX_TRIANGLES) {
                    warn(world, `buildPolyMeshDetail: a polygon has ${triangleCounts[0]} of at most ${MAX_TRIANGLES} triangles`);
                    triangleCounts[0] = MAX_TRIANGLES;
                }
            }
            markOutline();
        }

        /** Adds points to an edge where it is too far from the height samples. */
        function sampleEdge(from: int, to: int, settings: DetailSettings) {
            const { sampleDistance, sampleMaxError, inverseCellSize, cellHeight, searchRadius } = settings;
            // This only depends on the edge and not on its direction, so that there are no gaps between polygons.
            const isSameX = Math.abs(points[from * 3] - points[to * 3]) < 1e-6;
            const isSwapped = isSameX ? points[from * 3 + 2] > points[to * 3 + 2] : points[from * 3] > points[to * 3];
            const a = (isSwapped ? to : from) * 3;
            const b = (isSwapped ? from : to) * 3;
            const dx = points[b] - points[a];
            const dy = points[b + 1] - points[a + 1];
            const dz = points[b + 2] - points[a + 2];
            let count = Math.min(1 + Math.floor(Math.sqrt(dx * dx + dz * dz) / sampleDistance), MAX_VERTICES_PER_EDGE - 1);
            if (pointCounts[0] + count >= MAX_VERTICES) count = MAX_VERTICES - 1 - pointCounts[0];
            if (count < 2) return;
            for (let k = 0; k <= count; k++) {
                const u = k / count;
                const x = points[a] + dx * u;
                const z = points[a + 2] + dz * u;
                // Where there are several heights, the one closest to the edge is preferred.
                const height = heightAt(x, points[a + 1] + dy * u, z, inverseCellSize, cellHeight, searchRadius);
                edge[k * 3] = x;
                edge[k * 3 + 1] = height * cellHeight;
                edge[k * 3 + 2] = z;
            }

            let keptCount = 2;
            kept[0] = 0;
            kept[1] = count;
            for (let k = 0; k < keptCount - 1; ) {
                const start = kept[k];
                const end = kept[k + 1];
                let max = sampleMaxError * sampleMaxError;
                let furthest = -1;
                for (let m = start + 1; m < end; m++) {
                    const deviation = getDeviation(edge, m * 3, start * 3, end * 3);
                    if (deviation > max) {
                        max = deviation;
                        furthest = m;
                    }
                }
                if (furthest === -1) {
                    k++;
                    continue;
                }
                // Makes room for it. These are a few elements, which a loop moves faster than a call of `copyWithin` does.
                for (let m = keptCount++; m > k + 1; m--) kept[m] = kept[m - 1];
                kept[k + 1] = furthest;
            }

            for (let k = 1; k < keptCount - 1; k++) {
                outline[outlineCounts[0]++] = pointCounts[0];
                addPoint(edge, kept[isSwapped ? keptCount - 1 - k : k]);
            }
        }

        function addPoint(source: Float64Array, index: int) {
            const point = pointCounts[0]++;
            points[point * 3] = source[index * 3];
            points[point * 3 + 1] = source[index * 3 + 1];
            points[point * 3 + 2] = source[index * 3 + 2];
        }

        /** The distance between two points of the outline on the xz plane. */
        function getDistance(i: int, j: int): number {
            const dx = points[outline[j] * 3] - points[outline[i] * 3];
            const dz = points[outline[j] * 3 + 2] - points[outline[i] * 3 + 2];
            return Math.sqrt(dx * dx + dz * dz);
        }

        /** Triangulates the outline. Points from `cornerCount` on were added along the edges. */
        function triangulateOutline(cornerCount: int) {
            const length = outlineCounts[0];
            // Start with the corner of the polygon that makes the smallest triangle.
            let start = 0;
            let left = 1;
            let right = length - 1;
            let min = Number.POSITIVE_INFINITY;
            for (let i = 0; i < length; i++) {
                if (outline[i] >= cornerCount) continue;
                const before = previous(i, length);
                const following = next(i, length);
                const perimeter = getDistance(before, i) + getDistance(i, following) + getDistance(following, before);
                if (perimeter < min) {
                    start = i;
                    left = following;
                    right = before;
                    min = perimeter;
                }
            }
            addTriangle(outline[start], outline[left], outline[right]);

            // Then advance along both sides, taking the shorter step.
            while (next(left, length) !== right) {
                const nextLeft = next(left, length);
                const nextRight = previous(right, length);
                const leftLength = getDistance(left, nextLeft) + getDistance(nextLeft, right);
                const rightLength = getDistance(right, nextRight) + getDistance(left, nextRight);
                if (leftLength < rightLength) {
                    addTriangle(outline[left], outline[nextLeft], outline[right]);
                    left = nextLeft;
                } else {
                    addTriangle(outline[left], outline[nextRight], outline[right]);
                    right = nextRight;
                }
            }
        }

        function addTriangle(a: int, b: int, c: int) {
            const at = triangleCounts[0]++ * 4;
            triangles[at] = a;
            triangles[at + 1] = b;
            triangles[at + 2] = c;
            triangles[at + 3] = 0;
        }

        /** Samples the heights on a grid inside the polygon. Returns the number of samples. */
        function sampleInside(cornerCount: int, settings: DetailSettings): number {
            const { sampleDistance, cellSize, inverseCellSize, cellHeight, searchRadius } = settings;
            let minX = points[0];
            let minY = points[1];
            let minZ = points[2];
            let maxX = minX;
            let maxY = minY;
            let maxZ = minZ;
            for (let i = 3; i < cornerCount * 3; i += 3) {
                minX = Math.min(minX, points[i]);
                minY = Math.min(minY, points[i + 1]);
                minZ = Math.min(minZ, points[i + 2]);
                maxX = Math.max(maxX, points[i]);
                maxY = Math.max(maxY, points[i + 1]);
                maxZ = Math.max(maxZ, points[i + 2]);
            }
            const x0 = Math.floor(minX / sampleDistance);
            const x1 = Math.ceil(maxX / sampleDistance);
            const z0 = Math.floor(minZ / sampleDistance);
            const z1 = Math.ceil(maxZ / sampleDistance);
            let count = 0;
            for (let z = z0; z < z1; z++) {
                for (let x = x0; x < x1; x++) {
                    const px = x * sampleDistance;
                    const pz = z * sampleDistance;
                    // Skip samples outside of the polygon, or close to its edges.
                    if (getSignedDistance(points, cornerCount, px, pz) > -sampleDistance / 2) continue;
                    // Where there are several heights, the one closest to the middle of the polygon is preferred.
                    const height = heightAt(px, (maxY + minY) * 0.5, pz, inverseCellSize, cellHeight, searchRadius);
                    // Samples that are exactly on a grid would make the triangulation ambiguous.
                    samples[count * 3] = px + jitter(count, 0x8da6b343) * cellSize * 0.1;
                    samples[count * 3 + 1] = height * cellHeight;
                    samples[count * 3 + 2] = pz + jitter(count, 0xd8163841) * cellSize * 0.1;
                    count++;
                }
            }
            return count;
        }

        /** Adds the sample with the largest error, until all of them are close enough. */
        function addSamples(count: int, sampleMaxError: number) {
            while (pointCounts[0] < MAX_VERTICES) {
                updateFaces();
                const worst = findWorstSample(count, sampleMaxError);
                if (worst === -1) return;
                addPoint(samples, worst);
                // A sample without a position isn't inside of any triangle.
                samples[worst * 3] = Number.NaN;
                triangulatePoints();
            }
        }

        /** The sample that is the furthest above or below the mesh, or -1 when all of them are close enough. */
        function findWorstSample(count: int, sampleMaxError: number): number {
            const triangleCount = triangleCounts[0];
            let worst = -1;
            let max = sampleMaxError;
            for (let i = 0; i < count; i++) {
                const px = samples[i * 3];
                const py = samples[i * 3 + 1];
                const pz = samples[i * 3 + 2];
                // When several triangles contain the sample, the smallest error counts.
                let error = Number.POSITIVE_INFINITY;
                for (let t = 0; t < triangleCount; t++) {
                    const f = t * 3;
                    const d = t * 4;
                    const x = px - faceCorners[f];
                    const z = pz - faceCorners[f + 2];
                    const dot02 = toThird[f] * x + toThird[f + 2] * z;
                    const dot12 = toSecond[f] * x + toSecond[f + 2] * z;
                    const u = (dots[d + 2] * dot02 - dots[d + 1] * dot12) * dots[d + 3];
                    const v = (dots[d] * dot12 - dots[d + 1] * dot02) * dots[d + 3];
                    if ((+(u >= -1e-4) & +(v >= -1e-4) & +(u + v <= 1 + 1e-4)) !== 0) {
                        error = Math.min(error, Math.abs(faceCorners[f + 1] + toThird[f + 1] * u + toSecond[f + 1] * v - py));
                    }
                }
                if (error > max && error !== Number.POSITIVE_INFINITY) {
                    max = error;
                    worst = i;
                }
            }
            return worst;
        }

        /** Computes the parts of the height interpolation that don't depend on the sample. */
        function updateFaces() {
            for (let t = 0; t < triangleCounts[0]; t++) {
                const a = triangles[t * 4] * 3;
                const b = triangles[t * 4 + 1] * 3;
                const c = triangles[t * 4 + 2] * 3;
                const acx = points[c] - points[a];
                const acz = points[c + 2] - points[a + 2];
                const abx = points[b] - points[a];
                const abz = points[b + 2] - points[a + 2];
                const dot00 = acx * acx + acz * acz;
                const dot01 = acx * abx + acz * abz;
                const dot11 = abx * abx + abz * abz;
                const f = t * 3;
                faceCorners[f] = points[a];
                faceCorners[f + 1] = points[a + 1];
                faceCorners[f + 2] = points[a + 2];
                toThird[f] = acx;
                toThird[f + 1] = points[c + 1] - points[a + 1];
                toThird[f + 2] = acz;
                toSecond[f] = abx;
                toSecond[f + 1] = points[b + 1] - points[a + 1];
                toSecond[f + 2] = abz;
                const d = t * 4;
                dots[d] = dot00;
                dots[d + 1] = dot01;
                dots[d + 2] = dot11;
                dots[d + 3] = 1 / (dot00 * dot11 - dot01 * dot01);
            }
        }

        /** Sets the flags of the triangle edges that lie on the outline. */
        function markOutline() {
            const length = outlineCounts[0];
            // Only the points of this polygon are looked up, and a loop over those few is faster than a call of `fill`.
            const pointCount = pointCounts[0];
            for (let i = 0; i < pointCount; i++) after[i] = -1;
            for (let i = 0; i < length; i++) after[outline[i]] = outline[next(i, length)];
            for (let t = 0; t < triangleCounts[0] * 4; t += 4) {
                const a = triangles[t];
                const b = triangles[t + 1];
                const c = triangles[t + 2];
                let flags = 0;
                if (after[a] === b) flags |= DETAIL_EDGE_BOUNDARY;
                if (after[b] === c) flags |= DETAIL_EDGE_BOUNDARY << 2;
                if (after[c] === a) flags |= DETAIL_EDGE_BOUNDARY << 4;
                triangles[t + 3] = flags;
            }
        }

        return { buildDraft };
    },
);

/** A number from -1 to 1 that is different for every sample. */
function jitter(i: number, factor: number): number {
    return ((Math.imul(i, factor) & 0xffff) / 65535) * 2 - 1;
}

/** The squared distance in 3D from a point to the segment between two others. */
function getDeviation(points: Float64Array, p: number, a: number, b: number): number {
    const abx = points[b] - points[a];
    const aby = points[b + 1] - points[a + 1];
    const abz = points[b + 2] - points[a + 2];
    const d = abx * abx + aby * aby + abz * abz;
    const dot = abx * (points[p] - points[a]) + aby * (points[p + 1] - points[a + 1]) + abz * (points[p + 2] - points[a + 2]);
    const t = Math.max(0, Math.min(1, d > 0 ? dot / d : dot));
    const dx = points[a] + abx * t - points[p];
    const dy = points[a + 1] + aby * t - points[p + 1];
    const dz = points[a + 2] + abz * t - points[p + 2];
    return dx * dx + dy * dy + dz * dz;
}

/** The squared distance from a position to the outline of a polygon on the xz plane, negative when it is inside. */
function getSignedDistance(points: Float64Array, count: number, x: number, z: number): number {
    let min = Number.POSITIVE_INFINITY;
    let isInside = false;
    let j = count * 3 - 3;
    for (let i = 0; i < count * 3; i += 3) {
        const ax = points[j];
        const az = points[j + 2];
        const bx = points[i];
        const bz = points[i + 2];
        if (bz > z !== az > z && x < ((ax - bx) * (z - bz)) / (az - bz) + bx) isInside = !isInside;
        min = Math.min(min, distanceToSegmentSqr(x, z, ax, az, bx, bz));
        j = i;
    }
    return isInside ? -min : min;
}

/** The width of a convex polygon at its narrowest. */
function getMinExtent(points: Float64Array, count: number): number {
    let min = Number.POSITIVE_INFINITY;
    for (let i = 0; i < count; i++) {
        const n = next(i, count);
        let max = 0;
        for (let j = 0; j < count; j++) {
            if (j === i || j === n) continue;
            const distance = distanceToSegmentSqr(
                points[j * 3],
                points[j * 3 + 2],
                points[i * 3],
                points[i * 3 + 2],
                points[n * 3],
                points[n * 3 + 2],
            );
            max = Math.max(max, distance);
        }
        min = Math.min(min, max);
    }
    return Math.sqrt(min);
}
