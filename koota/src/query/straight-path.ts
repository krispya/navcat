import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { closestOnBoundary } from '../nav-mesh/closest';
import { findLink, findLinkTo, NO_REF, nodeRow, polyRow } from '../nav-mesh/nodes';
import { Areas, Attached, Links, NodeLinks, Nodes, OffMeshConnection, PartOf, Polygons } from '../nav-mesh/traits';
import { area2, distanceToSegmentSqr, isFiniteVec3, isSamePoint, isSamePosition } from '../shared/geometry';
import type { int } from '../shared/integers';
import { type RefList, resized } from '../shared/lists';

/** An off-mesh connection starts at the point. The next point is where it ends. */
export const POINT_OFF_MESH = 1;
/** The point is the end of the path. */
export const POINT_END = 2;

/** The corners of a path, in memory that is reused from one query to the next. */
export type PathPoints = {
    /** x, y and z of every point */
    positions: Float64Array;
    /** The node that is entered at each point. A path that ends in the middle of a corner has -1 there. */
    refs: Int32Array;
    /** `POINT_OFF_MESH` and `POINT_END` */
    flags: Uint8Array;
    length: number;
};

function createPathPoints(): PathPoints {
    return { positions: new Float64Array(24), refs: new Int32Array(8), flags: new Uint8Array(8), length: 0 };
}

export function pushPoint(points: PathPoints, position: Vec3, ref: number, flags: number) {
    const index = points.length++;
    if (index === points.refs.length) {
        points.positions = resized(points.positions, index * 6);
        points.refs = resized(points.refs, index * 2);
        points.flags = resized(points.flags, index * 2);
    }
    vec3.toBuffer(points.positions, position, index * 3);
    points.refs[index] = ref;
    points.flags[index] = flags;
}

/** Reads the position of a point. */
export function readPoint(out: Vec3, points: PathPoints, index: number): Vec3 {
    return vec3.fromBuffer(out, points.positions, index * 3);
}

export type StraightPath = {
    points: PathPoints;
    /** The path stops before the end, because the nodes aren't connected. */
    partial: boolean;
    /** The path stops because of `maxPoints`. */
    maxPointsReached: boolean;
};

export function createStraightPath(): StraightPath {
    return { points: createPathPoints(), partial: false, maxPointsReached: false };
}

/** Which polygon edges get a point where the path crosses them. */
export type Crossings = 'none' | 'all' | 'areas';

export type StraightPathOptions = {
    /** 0 for no limit */
    maxPoints?: number;
    /** `areas` is for edges between polygons with a different area */
    crossings?: Crossings;
};

const last = vec3.create();

/**
 * Adds a point. Returns whether the path is finished, because there is no space for more points or the end was added.
 *
 * The build writes this into its callers. `pullString` is too large for V8 to do that, and a call makes an object of `ref`
 * and of every coordinate that `isSamePoint` compares, which took as long as the rest of the query.
 */
/* @inline */ function addPoint(out: StraightPath, position: Vec3, ref: number, flags: number, maxPoints: number): boolean {
    const { points } = out;
    const { length } = points;
    // Off-mesh connections always get points of their own.
    if (length > 0 && ((points.flags[length - 1] | flags) & POINT_OFF_MESH) === 0) {
        const { positions } = points;
        const at = length * 3;
        if (isSamePoint(positions[at - 3], positions[at - 2], positions[at - 1], position[0], position[1], position[2])) {
            points.refs[length - 1] = ref;
            return false;
        }
    }
    // Also written in here, for the same reason.
    /* @inline */ pushPoint(points, position, ref, flags);
    if (length + 1 >= maxPoints) {
        out.maxPointsReached = true;
        return true;
    }
    return (flags & POINT_END) !== 0;
}

const crossed = vec3.create();

const LEFT = 1;
const RIGHT = 2;

const corner = vec3.create();
const endPosition = vec3.create();
const takeoff = vec3.create();
const landing = vec3.create();

/** The side of the funnel to go around before an off-mesh connection, or 0. */
function sideBefore(points: PathPoints, left: Vec3, right: Vec3, start: Vec3): number {
    readPoint(last, points, points.length - 1);
    if (isSamePosition(last, right) || isSamePosition(last, left)) return 0;
    const rightArea = area2(last[0], last[2], right[0], right[2], start[0], start[2]);
    const leftArea = area2(last[0], last[2], left[0], left[2], start[0], start[2]);
    if (rightArea <= 0 && leftArea < 0) return LEFT;
    return leftArea >= 0 && rightArea > 0 ? RIGHT : 0;
}

/**
 * Adds points where the segment from the last point to `end` crosses the edges between nodes. Returns whether the path is
 * finished.
 */
function addCrossings(
    world: World,
    out: StraightPath,
    refs: Int32Array,
    first: int,
    last: int,
    end: Vec3,
    maxPoints: number,
    crossings: Crossings,
): boolean {
    const links = world.get(Links)!.columns;
    const nodeLinks = world.get(NodeLinks)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const { to: ends, left: lefts, right: rights } = links;
    const { area: areas } = world.get(Areas)!.columns;
    const { corners } = world.get(Polygons)!.columns;
    const { points } = out;
    if (points.length === 0) return false;
    const startX = points.positions[points.length * 3 - 3];
    const startZ = points.positions[points.length * 3 - 1];
    let to = nodeRow(world, refs[first]);
    if (to === -1) return false;
    for (let i = first; i < last; i++) {
        const from = to;
        const link = findLinkTo(nodeLinks, links, nodes, from, refs[i + 1]);
        if (link === -1) break;
        to = ends[link];
        if (crossings === 'areas' && areas[from] === areas[to]) continue;
        const p = link * 3;
        const x = lefts[p];
        const y = lefts[p + 1];
        const z = lefts[p + 2];
        const abx = end[0] - startX;
        const abz = end[2] - startZ;
        const dcx = rights[p] - x;
        const dcy = rights[p + 1] - y;
        const dcz = rights[p + 2] - z;
        const acx = startX - x;
        const acz = startZ - z;
        const denominator = dcz * abx - dcx * abz;
        if (Math.abs(denominator) < 1e-12) continue;
        const s = (dcx * acz - dcz * acx) / denominator;
        const t = (abx * acz - abz * acx) / denominator;
        if (!(s >= 0 && s <= 1 && t >= 0 && t <= 1)) continue;
        vec3.set(crossed, x + t * dcx, y + t * dcy, z + t * dcz);
        const flags = corners[to * 2 + 1] === 0 ? POINT_OFF_MESH : 0;
        if (addPoint(out, crossed, refs[i + 1], flags, maxPoints)) {
            out.partial = true;
            return true;
        }
    }
    return false;
}

/**
 * Finds the end points of an off-mesh connection when entering it from a node, which can be -1. Returns the polygon it leads to,
 * or `NO_REF` when the node isn't one of a connection.
 */
export function readCrossing(world: World, start: Vec3, end: Vec3, from: int, node: int): number {
    const { entity: nodeRefs } = world.get(Nodes)!.columns;
    const links = world.get(Links)!.columns;
    const { edge: edges } = links;
    if (node === -1) return NO_REF;
    const connection = (nodeRefs[node] as Entity).targetFor(PartOf);
    const attached = connection?.get(Attached);
    if (connection === undefined || attached?.node !== nodeRefs[node]) return NO_REF;
    const ends = connection.get(OffMeshConnection)!;
    const link = from === -1 ? -1 : findLink(world.get(NodeLinks)!.columns, links, from, node);
    const isFromStart = link === -1 || (edges[link] & 0xff) === 0;
    vec3.copy(start, isFromStart ? ends.start : ends.end);
    vec3.copy(end, isFromStart ? ends.end : ends.start);
    return isFromStart ? attached.endRef : attached.startRef;
}

/** `findStraightPath` for `count` references, starting at `offset`. */
export function pullString(
    world: World,
    out: StraightPath,
    start: Vec3,
    end: Vec3,
    refs: Int32Array,
    offset: int,
    count: int,
    maxPoints: number,
    crossings: Crossings,
): boolean {
    const links = world.get(Links)!.columns;
    const nodeLinks = world.get(NodeLinks)!.columns;
    const nodes = world.get(Nodes)!.columns;
    const { to: ends, left: lefts, right: rights } = links;
    const { corners } = world.get(Polygons)!.columns;
    const { points } = out;
    points.length = 0;
    out.partial = false;
    out.maxPointsReached = false;
    if (count === 0) return false;
    const last = offset + count - 1;
    const firstPoly = polyRow(world, refs[offset]);
    const lastPoly = polyRow(world, refs[last]);
    if (firstPoly === -1 || lastPoly === -1) return false;
    closestOnBoundary(world, corner, firstPoly, start);
    closestOnBoundary(world, endPosition, lastPoly, end);
    if (addPoint(out, corner, refs[offset], 0, maxPoints)) {
        out.partial = true;
        return true;
    }

    const hasCrossings = crossings !== 'none';
    // The funnel: where it starts, and the corners it is between. These are numbers, because V8 only inlines so many
    // calls into one function.
    let x = corner[0];
    let y = corner[1];
    let z = corner[2];
    let apexIndex = offset;
    let leftX = x;
    let leftY = y;
    let leftZ = z;
    let leftIndex = offset;
    let isLeftAtApex = true;
    let rightX = x;
    let rightY = y;
    let rightZ = z;
    let rightIndex = offset;
    let isRightAtApex = true;
    // The node that is entered at each side. After an off-mesh connection that isn't the one after the portal.
    let leftRef = refs[offset];
    let rightRef = leftRef;
    // The rows of the node that the last portal led to, and of the ones after each side.
    let to = firstPoly;
    let leftNode = to;
    let rightNode = to;

    for (let i = offset; i <= last && count > 1; i++) {
        // The portal to the next node, or the end.
        let toRef: number = NO_REF;
        let toLeftX = endPosition[0];
        let toLeftY = endPosition[1];
        let toLeftZ = endPosition[2];
        let toRightX = toLeftX;
        let toRightY = toLeftY;
        let toRightZ = toLeftZ;
        if (i !== last) {
            toRef = refs[i + 1];
            const from = to;
            const link = findLinkTo(nodeLinks, links, nodes, from, toRef);
            if (link === -1) {
                // The path is broken here: go as far as possible.
                if (corners[from * 2 + 1] === 0) return false;
                closestOnBoundary(world, endPosition, from, end);
                out.partial = true;
                if (!hasCrossings || !addCrossings(world, out, refs, apexIndex, i, endPosition, maxPoints, crossings)) {
                    addPoint(out, endPosition, refs[i], 0, maxPoints);
                }
                return true;
            }

            to = ends[link];

            // An off-mesh connection.
            if (corners[to * 2 + 1] === 0) {
                const landingRef: number = readCrossing(world, takeoff, landing, from, to);
                if (landingRef === NO_REF) return false;
                if (hasCrossings && addCrossings(world, out, refs, apexIndex, i, takeoff, maxPoints, crossings)) return true;

                // Go around the last corner before the connection.
                const left = vec3.fromValues(leftX, leftY, leftZ);
                const right = vec3.fromValues(rightX, rightY, rightZ);
                const side = sideBefore(points, left, right, takeoff);
                if (side === LEFT && addPoint(out, left, leftRef, 0, maxPoints)) return true;
                if (side === RIGHT && addPoint(out, right, rightRef, 0, maxPoints)) return true;
                if (addPoint(out, takeoff, toRef, POINT_OFF_MESH, maxPoints)) return true;
                if (addPoint(out, landing, landingRef, 0, maxPoints)) return true;

                // Start over from the other end.
                x = leftX = rightX = landing[0];
                y = leftY = rightY = landing[1];
                z = leftZ = rightZ = landing[2];
                leftRef = rightRef = landingRef;
                apexIndex = leftIndex = rightIndex = i + 1;
                isLeftAtApex = isRightAtApex = true;
                continue;
            }
            const p = link * 3;
            toLeftX = lefts[p];
            toLeftY = lefts[p + 1];
            toLeftZ = lefts[p + 2];
            toRightX = rights[p];
            toRightY = rights[p + 1];
            toRightZ = rights[p + 2];
        }
        // When starting right at the edge, skip it.
        if (i === offset && distanceToSegmentSqr(x, z, toLeftX, toLeftZ, toRightX, toRightZ) < 1e-6) continue;

        // Narrow the funnel, or go around the corner when one side crosses the other.
        let side = 0;
        if (area2(x, z, rightX, rightZ, toRightX, toRightZ) <= 0) {
            if (
                isRightAtApex ||
                area2(x, z, leftX, leftZ, toRightX, toRightZ) > 0 ||
                isSamePoint(x, y, z, rightX, rightY, rightZ)
            ) {
                isRightAtApex = false;
                rightX = toRightX;
                rightY = toRightY;
                rightZ = toRightZ;
                rightRef = toRef;
                rightIndex = i;
                rightNode = to;
            } else {
                side = LEFT;
            }
        }
        if (side === 0 && area2(x, z, leftX, leftZ, toLeftX, toLeftZ) >= 0) {
            if (isLeftAtApex || area2(x, z, rightX, rightZ, toLeftX, toLeftZ) < 0 || isSamePoint(x, y, z, leftX, leftY, leftZ)) {
                isLeftAtApex = false;
                leftX = toLeftX;
                leftY = toLeftY;
                leftZ = toLeftZ;
                leftRef = toRef;
                leftIndex = i;
                leftNode = to;
            } else {
                side = RIGHT;
            }
        }
        if (side === 0) continue;

        // The corner becomes the start of the next funnel.
        if (side === LEFT) {
            x = rightX = leftX;
            y = rightY = leftY;
            z = rightZ = leftZ;
            i = rightIndex = leftIndex;
            to = rightNode = leftNode;
            rightRef = leftRef;
        } else {
            x = leftX = rightX;
            y = leftY = rightY;
            z = leftZ = rightZ;
            i = leftIndex = rightIndex;
            to = leftNode = rightNode;
            leftRef = rightRef;
        }
        vec3.set(corner, x, y, z);
        if (hasCrossings && addCrossings(world, out, refs, apexIndex, i, corner, maxPoints, crossings)) return true;
        if (addPoint(out, corner, leftRef, leftRef === NO_REF ? POINT_END : 0, maxPoints)) return true;
        apexIndex = i;
        isLeftAtApex = isRightAtApex = true;
    }
    if (hasCrossings && count > 1 && addCrossings(world, out, refs, apexIndex, last, endPosition, maxPoints, crossings))
        return true;
    addPoint(out, endPosition, refs[last], POINT_END, maxPoints);
    return true;
}

/**
 * Finds the shortest line through a path of nodes, with a point at every corner ("string pulling").
 *
 * The start and end are moved into the first and last node. Returns `false` when the path is empty, or when one of those
 * isn't a polygon.
 */
export function findStraightPath(
    out: StraightPath,
    world: World,
    start: Vec3,
    end: Vec3,
    path: RefList,
    options?: StraightPathOptions,
): boolean {
    if (!isFiniteVec3(start) || !isFiniteVec3(end)) {
        out.points.length = 0;
        return false;
    }
    const maxPoints = options?.maxPoints || 0x7fffffff;
    const crossings = options?.crossings ?? 'none';
    return pullString(world, out, start, end, path.refs, 0, path.length, maxPoints, crossings);
}
