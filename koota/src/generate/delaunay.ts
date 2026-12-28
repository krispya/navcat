import type { World } from 'koota';
import type { int } from '../shared/integers';
import { overTables } from '../shared/tables';
import { logError, warn } from './logs';
import { previous } from './planar';
import { DetailDraft, DetailPoints, DraftEdges, DraftTriangles, OutlinePoints } from './traits';

/** No triangle was found on this side of the edge yet. */
const UNDEFINED = -1;
/** The edge is on the outline. */
const OUTLINE = -2;

const TOLERANCE = 0.001;
const NO_POINT = 0xff;

/** The most edges that there can be per point. */
export const EDGES_PER_POINT = 10;

/** The traits that `delaunay` needs, for loops that call it. */
export const DELAUNAY_TRAITS = [DetailPoints, OutlinePoints, DraftEdges, DraftTriangles, DetailDraft] as const;

/** Delaunay triangulation on the xz plane that keeps the edges of the outline. */
export const delaunay = overTables(
    DELAUNAY_TRAITS,
    (
        { position: points },
        { point: outline },
        { a: starts, b: ends, left, right },
        { corners: triangles },
        { pointCount: pointCounts, outlineCount: outlineCounts, triangleCount: triangleCounts, edgeCount: edgeCounts },
        world: World,
    ) => {
        /** Replaces the triangles of the draft with ones between all of its points. */
        function triangulatePoints() {
            const outlineCount = outlineCounts[0];
            edgeCounts[0] = 0;
            triangleCounts[0] = 0;
            for (let i = 0; i < outlineCount; i++) {
                addEdge(outline[previous(i, outlineCount)], outline[i], OUTLINE, UNDEFINED);
            }
            for (let edge = 0; edge < edgeCounts[0]; edge++) {
                if (left[edge] === UNDEFINED) completeTriangle(edge);
                if (right[edge] === UNDEFINED) completeTriangle(edge);
            }

            // Collect the triangles from the edges of each one.
            // A loop, because a call of `fill` takes longer than it takes to write these few values.
            const cornersEnd = triangleCounts[0] * 4;
            for (let i = 0; i < cornersEnd; i++) triangles[i] = NO_POINT;
            for (let edge = 0; edge < edgeCounts[0]; edge++) {
                addCorners(right[edge], starts[edge], ends[edge]);
                addCorners(left[edge], ends[edge], starts[edge]);
            }
            for (let i = 0; i < triangleCounts[0]; ) {
                if (triangles[i * 4] !== NO_POINT && triangles[i * 4 + 1] !== NO_POINT && triangles[i * 4 + 2] !== NO_POINT) {
                    i++;
                    continue;
                }
                warn(world, `Delaunay: triangle ${i} is incomplete`);
                const last = --triangleCounts[0];
                triangles.copyWithin(i * 4, last * 4, last * 4 + 4);
            }
        }

        function addCorners(triangle: int, from: int, to: int) {
            if (triangle < 0) return;
            const at = triangle * 4;
            if (triangles[at] === NO_POINT) {
                triangles[at] = from;
                triangles[at + 1] = to;
            } else if (triangles[at] === to) {
                triangles[at + 2] = from;
            } else if (triangles[at + 1] === from) {
                triangles[at + 2] = to;
            }
        }

        /** The edge between two points, or -1. */
        function findEdge(a: int, b: int): number {
            const count = edgeCounts[0];
            for (let edge = 0; edge < count; edge++) {
                if ((starts[edge] === a && ends[edge] === b) || (starts[edge] === b && ends[edge] === a)) return edge;
            }
            return -1;
        }

        function addEdge(a: int, b: int, leftTriangle: int, rightTriangle: int) {
            if (edgeCounts[0] >= pointCounts[0] * EDGES_PER_POINT) {
                logError(world, 'Delaunay: too many edges');
                return;
            }
            if (findEdge(a, b) !== -1) return;
            const edge = edgeCounts[0]++;
            starts[edge] = a;
            ends[edge] = b;
            left[edge] = leftTriangle;
            right[edge] = rightTriangle;
        }

        /** Sets the triangle to the left of the edge from `a` to `b`, unless it already has one. */
        function setLeft(edge: int, a: int, b: int, triangle: int) {
            if (starts[edge] === a && ends[edge] === b) {
                if (left[edge] === UNDEFINED) left[edge] = triangle;
            } else if (starts[edge] === b && ends[edge] === a) {
                if (right[edge] === UNDEFINED) right[edge] = triangle;
            }
        }

        function addLeft(a: int, b: int, triangle: int) {
            const edge = findEdge(a, b);
            if (edge === -1) addEdge(a, b, triangle, UNDEFINED);
            else setLeft(edge, a, b, triangle);
        }

        /** Finds the triangle on an open side of an edge. */
        function completeTriangle(edge: int) {
            const pointCount = pointCounts[0];
            const isLeft = left[edge] === UNDEFINED;
            const a = isLeft ? starts[edge] : ends[edge];
            const b = isLeft ? ends[edge] : starts[edge];
            const ax = points[a * 3];
            const az = points[a * 3 + 2];
            const abx = points[b * 3] - ax;
            const abz = points[b * 3 + 2] - az;
            const abSqr = abx * abx + abz * abz;

            // The best point is the one whose circle through a and b contains no other point.
            let best = -1;
            let centerX = 0;
            let centerZ = 0;
            let radius = 0;
            for (let p = 0; p < pointCount; p++) {
                const x = points[p * 3] - ax;
                const z = points[p * 3 + 2] - az;
                const area = abx * z - abz * x;
                if (area <= 1e-5 || p === a || p === b) continue;
                if (best !== -1) {
                    const dx = points[p * 3] - centerX;
                    const dz = points[p * 3 + 2] - centerZ;
                    const distance = Math.sqrt(dx * dx + dz * dz);
                    if (distance > radius * (1 + TOLERANCE)) continue;
                    // Points on the circle are ambiguous. Make sure that the new edges don't cross others.
                    if (distance >= radius * (1 - TOLERANCE) && (crossesEdge(a, p) || crossesEdge(b, p))) continue;
                }
                best = p;
                const lengthSqr = x * x + z * z;
                const d = 0.5 / area;
                const cx = (z * abSqr - abz * lengthSqr) * d;
                const cz = (abx * lengthSqr - x * abSqr) * d;
                centerX = cx + ax;
                centerZ = cz + az;
                radius = Math.sqrt(cx * cx + cz * cz);
            }

            if (best === -1) {
                setLeft(edge, a, b, OUTLINE);
                return;
            }
            const triangle = triangleCounts[0]++;
            setLeft(edge, a, b, triangle);
            addLeft(best, a, triangle);
            addLeft(b, best, triangle);
        }

        /** Whether the segment between two points crosses an edge. Edges that share a point with it don't count. */
        function crossesEdge(c: int, d: int): boolean {
            const cx = points[c * 3];
            const cz = points[c * 3 + 2];
            const dx = points[d * 3];
            const dz = points[d * 3 + 2];
            const count = edgeCounts[0];
            for (let edge = 0; edge < count; edge++) {
                const a = starts[edge];
                const b = ends[edge];
                if (a === c || a === d || b === c || b === d) continue;
                const ax = points[a * 3];
                const az = points[a * 3 + 2];
                const abx = points[b * 3] - ax;
                const abz = points[b * 3 + 2] - az;
                const a1 = abx * (dz - az) - abz * (dx - ax);
                const a2 = abx * (cz - az) - abz * (cx - ax);
                if (a1 * a2 >= 0) continue;
                const a3 = (dx - cx) * (az - cz) - (dz - cz) * (ax - cx);
                if (a3 * (a3 + a2 - a1) < 0) return true;
            }
            return false;
        }

        return { triangulatePoints };
    },
);
