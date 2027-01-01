import type { BuildLogger } from '../build-log/actions';
import { crosses, isInCorner, next, previous } from '../shared/planar';
import { resize } from '../shared/rows';
import type { ContourSet } from './data';
import { getVertices, isBefore, VERTEX } from './vertices';

type Hole = { contour: number; x: number; z: number; leftmost: number };

/** Joins the holes of each region to its outline. What is joined gets new vertices. */
export function joinHoles(log: BuildLogger, contourSet: ContourSet) {
    const { count: contourCount, columns } = contourSet.contours;
    const { start: starts, count: counts, region: regions } = columns;
    const { point } = contourSet.contourVertices.columns;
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
            if (outlines.has(region)) log.logError(`buildContours: region ${region} has several outlines`);
            outlines.set(region, contour);
            continue;
        }
        const vertices = getVertices(contourSet, contour);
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
        if (outline !== undefined) joinRegionHoles(log, contourSet, outline, holes);
        else log.logError(`buildContours: region ${region} has no outline, the simplification is likely too aggressive`);
    }
}

function joinRegionHoles(log: BuildLogger, contourSet: ContourSet, outline: number, holes: Hole[]) {
    const contours = contourSet.contours.columns;
    const vertices = contourSet.contourVertices;
    holes.sort((a, b) => a.x - b.x || a.z - b.z);
    for (let h = 0; h < holes.length; h++) {
        const hole = holes[h].contour;
        const count = contours.count[hole];
        let vertex = holes[h].leftmost;
        let end = -1;
        const corners = getVertices(contourSet, hole);
        for (let tries = 0; tries < count && end === -1; tries++) {
            if (tries > 0) vertex = next(vertex, count);
            end = findDiagonal(contourSet, outline, holes, h, corners[vertex * VERTEX], corners[vertex * VERTEX + 2]);
        }
        if (end === -1) {
            log.warn('joinHoles: found no way to join a hole to the outline');
            continue;
        }

        // Go around the outline, cross over to the hole, go around it, and return.
        const joinedCount = contours.count[outline] + count + 2;
        const joinedStart = vertices.count;
        resize(vertices, joinedStart + joinedCount);
        const a = getVertices(contourSet, outline);
        const b = getVertices(contourSet, hole);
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
function findDiagonal(contourSet: ContourSet, contour: number, holes: Hole[], h: number, x: number, z: number): number {
    // Diagonals can only end at vertices that face the vertex of the hole.
    const outline = getVertices(contourSet, contour);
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
            isBlocked = crossesContour(getVertices(contourSet, holes[k].contour), px, pz, x, z, -1);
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
