import type { World } from 'koota';
import { type Vec3, vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { BV, BV_INDEX, BV_LIMIT, BV_MAX, BV_MIN, BV_Y, GUARD, pack } from '../nav-mesh/bv-tree';
import { NO_REF, nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { DETAIL_EDGE_BOUNDARY } from '../nav-mesh/tile';
import { tileLoops } from '../nav-mesh/tiles';
import {
    BvNodes,
    Detail,
    Faces,
    FoundTiles,
    Links,
    NodeLinks,
    NodeRef,
    OutlineEdges,
    Points,
    Polygon,
    TileBounds,
} from '../nav-mesh/traits';
import { closestT, lerpPoints } from '../shared/geometry';
import type { int } from '../shared/integers';
import { isFiniteVec3, pushRef, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';
import { filterLoops } from './filter-loops';

/** Slack on the distance to the bounds of a polygon, so that a rounding error can't wrongly skip it. */
const BOUNDS_SLACK = 1e-3;

export type NearestPoly = {
    /** the polygon, or -1 */
    ref: number;
    /** the closest point on the polygon */
    position: Vec3;
};

export function createNearestPoly(): NearestPoly {
    return { ref: NO_REF, position: vec3.create() };
}

export type ClosestPoint = {
    position: Vec3;
    /** whether the point is straight above or below the polygon */
    isOverPoly: boolean;
};

export function createClosestPoint(): ClosestPoint {
    return { position: vec3.create(), isOverPoly: false };
}

/** The start of a query box in the units of the bounding volume tree of a tile. */
function quantizeMin(value: number, min: number, max: number, factor: number): number {
    return Math.floor(factor * (Math.max(Math.min(value, max), min) - min)) & 0xfffe;
}

function quantizeMax(value: number, min: number, max: number, factor: number): number {
    return Math.floor(factor * (Math.max(Math.min(value, max), min) - min) + 1) | 1;
}

const candidate = vec3.create();
/** the box around the position of `nearestPoly` */
const box: Box3 = [0, 0, 0, 0, 0, 0];

/** Finding polygons and the points on them, as loops over the columns of a world. Polygons are indices, unless they are called `ref`. */
export const closestLoops = overTables(
    [Polygon, Points, Detail, Faces, OutlineEdges, TileBounds, BvNodes, FoundTiles, NodeRef, NodeLinks, Links],
    (
        { corners },
        { position: points },
        { faces, edges },
        { corner: faceCorners, toSecond, toThird, area: areas, points: triangles },
        { start: starts, way: ways, lengthSqr: lengths },
        { bounds: tileBounds, quantFactor, walkableClimb, bvNodes },
        { packed: tree },
        { tile: found },
        { ref: refs },
        { range: ranges },
        { to: ends, left: lefts, right: rights },
        world,
    ) => {
        const { canEnter } = filterLoops(world);
        const { hasNode, polyIndex, findLink } = nodeLoops(world);
        const { collectTiles } = tileLoops(world);

        /**
         * Whether a position is above or below a polygon, or on its outline.
         *
         * Which edges are next to the position is hard to predict, so this combines comparisons as numbers instead of branching.
         */
        function isOverPoly(index: int, position: Vec3): boolean {
            const x = position[0];
            const z = position[2];
            const first = corners[index * 2] * 3;
            const last = first + corners[index * 2 + 1] * 3;
            let inside = 0;
            let onOutline = 0;
            let xj = points[last - 3];
            let zj = points[last - 1];
            let beforeZj = points[last - 4];
            for (let i = first; i < last; i += 3) {
                const xi = points[i];
                const zi = points[i + 2];
                const side = (zi - zj) * (x - xi) - (xi - xj) * (z - zi);
                const up = +(z >= zj) & +(z < zi);
                const down = +(z > zi) & +(z <= zj);
                const crosses = (up & +(side > 0)) | (down & +(side < 0));
                onOutline |= (up | down) & +(side === 0);
                if (z === zj) {
                    // The ray passes through vertex j. Only count it if the outline continues in the same direction.
                    inside ^= crosses & +(up !== 0 ? z > beforeZj : z < beforeZj);
                    if (z === zi && ((x >= xj && x <= xi) || (x >= xi && x <= xj))) onOutline = 1;
                } else {
                    inside ^= crosses;
                }
                beforeZj = zj;
                xj = xi;
                zj = zi;
            }
            return (inside | onOutline) !== 0;
        }

        /**
         * Finds the point on the surface of a polygon at a position that is inside it in the xz plane. `out` can be the position.
         *
         * This writes the point instead of returning its height, because V8 makes an object of a number that a function returns
         * when it doesn't write the function into its caller.
         */
        function surfacePoint(out: Vec3, index: int, position: Vec3) {
            const x = position[0];
            const z = position[2];
            out[0] = x;
            out[2] = z;
            const end = faces[index * 2 + 1];
            for (let face = faces[index * 2]; face < end; face++) {
                const f = face * 3;
                const px = x - faceCorners[f];
                const pz = z - faceCorners[f + 2];
                const u = toSecond[f + 2] * px - toSecond[f] * pz;
                const v = toThird[f] * pz - toThird[f + 2] * px;
                const area = areas[face];
                // Which triangle it is in is hard to predict, so this combines comparisons as numbers instead of branching.
                if ((+(u >= 0) & +(v >= 0) & +(u + v <= area)) !== 0) {
                    out[1] = faceCorners[f + 1] + (toThird[f + 1] * u + toSecond[f + 1] * v) / area;
                    return;
                }
            }
            out[1] = heightOnEdges(index, x, z);
        }

        /** The height for a position on an edge that is just outside of every triangle because of rounding. */
        function heightOnEdges(index: int, x: number, z: number): number {
            const first = corners[index * 2] * 3;
            const end = faces[index * 2 + 1] * 4;
            let min = Number.MAX_VALUE;
            let height = 0;
            for (let t = faces[index * 2] * 4; t < end; t += 4) {
                const flags = triangles[t + 3];
                for (let i = 0; i < 3; i++) {
                    const corner = i === 0 ? 2 : i - 1;
                    const from = triangles[t + corner];
                    const to = triangles[t + i];
                    // Inner edges are shared by two triangles, look at them once.
                    if (((flags >> (corner * 2)) & DETAIL_EDGE_BOUNDARY) === 0 && from < to) continue;
                    const a = first + from * 3;
                    const b = first + to * 3;
                    const s = closestT(x, z, points[a], points[a + 2], points[b], points[b + 2]);
                    const dx = points[a] + s * (points[b] - points[a]) - x;
                    const dz = points[a + 2] + s * (points[b + 2] - points[a + 2]) - z;
                    const distance = dx * dx + dz * dz;
                    if (distance < min) {
                        min = distance;
                        height = points[a + 1] + s * (points[b + 1] - points[a + 1]);
                    }
                }
            }
            return height;
        }

        /** Finds the point on the outline of a polygon closest to a position in the xz plane. */
        function closestOnOutline(out: Vec3, index: int, position: Vec3) {
            const x = position[0];
            const z = position[2];
            const end = edges[index * 2 + 1];
            let min = Number.MAX_VALUE;
            let nearest = -1;
            let closest = 0;
            for (let edge = edges[index * 2]; edge < end; edge++) {
                const ax = starts[edge * 3];
                const az = starts[edge * 3 + 2];
                const abx = ways[edge * 3];
                const abz = ways[edge * 3 + 2];
                const lengthSqr = lengths[edge];
                const along = abx * (x - ax) + abz * (z - az);
                const t = Math.max(0, Math.min(1, lengthSqr > 0 ? along / lengthSqr : along));
                const dx = ax + t * abx - x;
                const dz = az + t * abz - z;
                const distance = dx * dx + dz * dz;
                if (distance < min) {
                    min = distance;
                    nearest = edge;
                    closest = t;
                }
            }
            if (nearest === -1) {
                vec3.zero(out);
                return;
            }
            out[0] = starts[nearest * 3] + closest * ways[nearest * 3];
            out[1] = starts[nearest * 3 + 1] + closest * ways[nearest * 3 + 1];
            out[2] = starts[nearest * 3 + 2] + closest * ways[nearest * 3 + 2];
        }

        /** Finds the point on a polygon closest to a position. Returns whether the position is over the polygon. */
        function closestOnPoly(out: Vec3, index: int, position: Vec3): boolean {
            if (isOverPoly(index, position)) {
                surfacePoint(out, index, position);
                return true;
            }
            closestOnOutline(out, index, position);
            return false;
        }

        /** Like `closestOnPoly`, without the height detail of the edges. */
        function closestOnBoundary(out: Vec3, index: int, position: Vec3) {
            const x = position[0];
            const z = position[2];
            if (isOverPoly(index, position)) {
                surfacePoint(out, index, position);
                return;
            }
            const first = corners[index * 2] * 3;
            const end = first + corners[index * 2 + 1] * 3;
            let min = Number.MAX_VALUE;
            let closestA = first;
            let closestB = first;
            let closest = 0;
            for (let a = first; a < end; a += 3) {
                const b = a + 3 === end ? first : a + 3;
                const ax = points[a];
                const az = points[a + 2];
                const abx = points[b] - ax;
                const abz = points[b + 2] - az;
                const lengthSqr = abx * abx + abz * abz;
                const along = abx * (x - ax) + abz * (z - az);
                const t = Math.max(0, Math.min(1, lengthSqr > 0 ? along / lengthSqr : along));
                const dx = ax + t * abx - x;
                const dz = az + t * abz - z;
                const distance = dx * dx + dz * dz;
                if (distance < min) {
                    min = distance;
                    closestA = a;
                    closestB = b;
                    closest = t;
                }
            }
            lerpPoints(out, points, closestA, closestB, closest);
        }

        /**
         * Finds the polygon nearest to a position, among those that touch the box around it. Returns its index or -1, and writes
         * the closest position to `out`.
         *
         * Polygons straight above or below that are within the walkable climb count as having no distance.
         */
        function nearestPoly(out: Vec3, center: Vec3, halfExtents: Vec3, filter: QueryFilter): number {
            const { includeFlags, excludeFlags, passes } = filter;
            const x = center[0];
            const y = center[1];
            const z = center[2];
            const minX = x - halfExtents[0];
            const minY = y - halfExtents[1];
            const minZ = z - halfExtents[2];
            const maxX = x + halfExtents[0];
            const maxY = y + halfExtents[1];
            const maxZ = z + halfExtents[2];
            let nearest = -1;
            let min = Number.MAX_VALUE;

            box[0] = minX;
            box[1] = minY;
            box[2] = minZ;
            box[3] = maxX;
            box[4] = maxY;
            box[5] = maxZ;
            const tileCount = collectTiles(box);
            for (let i = 0; i < tileCount; i++) {
                const tile = found[i];
                const tileX = tileBounds[tile * 6];
                const tileY = tileBounds[tile * 6 + 1];
                const tileZ = tileBounds[tile * 6 + 2];
                const endX = tileBounds[tile * 6 + 3];
                const endY = tileBounds[tile * 6 + 4];
                const endZ = tileBounds[tile * 6 + 5];
                const q = quantFactor[tile];
                const climb = walkableClimb[tile];
                const boxMin = pack(quantizeMin(minX, tileX, endX, q), quantizeMin(minZ, tileZ, endZ, q));
                const boxMax = pack(quantizeMax(maxX, tileX, endX, q), quantizeMax(maxZ, tileZ, endZ, q)) | GUARD;
                const boxY = pack(quantizeMax(maxY, tileY, endY, q), BV_LIMIT - quantizeMin(minY, tileY, endY, q)) | GUARD;
                const centerX = (x - tileX) * q;
                const centerZ = (z - tileZ) * q;
                const scale = 1 / q;

                let node = bvNodes[tile * 2];
                const end = bvNodes[tile * 2 + 1];
                while (true) {
                    // Goes to the next polygon that could be nearer. This is a loop without calls, because V8 checks the arrays
                    // again after every call.
                    let index = -1;
                    let isInBounds = false;
                    while (node < end) {
                        const next = tree[node * BV + BV_INDEX];
                        const nodeMin = tree[node * BV + BV_MIN];
                        const nodeMax = tree[node * BV + BV_MAX];
                        const comparison = (nodeMax - boxMin) & (boxMax - nodeMin) & (boxY - tree[node * BV + BV_Y]);
                        if ((comparison & GUARD) === GUARD) {
                            // Everything below a node is at least this far away. The bounds were rounded inwards by up to a cell.
                            const beforeX = (nodeMin & BV_LIMIT) - centerX;
                            const afterX = centerX - (nodeMax & BV_LIMIT);
                            const beforeZ = (nodeMin >>> 16) - centerZ;
                            const afterZ = centerZ - ((nodeMax >>> 16) & BV_LIMIT);
                            const dx = Math.max(0, (Math.max(beforeX, afterX) - 1) * scale - BOUNDS_SLACK);
                            const dz = Math.max(0, (Math.max(beforeZ, afterZ) - 1) * scale - BOUNDS_SLACK);
                            const distance = dx * dx + dz * dz;
                            if (distance < min) {
                                node++;
                                if (next < 0) continue;
                                index = next;
                                isInBounds = distance === 0;
                                break;
                            }
                        }
                        node += next < 0 ? -next : 1;
                    }
                    if (index === -1) break;
                    if (!canEnter(index, includeFlags, excludeFlags, passes)) continue;

                    // A polygon only replaces the nearest one when it is strictly nearer, so skipping nodes doesn't change the
                    // result.
                    let distance: number;
                    if (isInBounds && isOverPoly(index, center)) {
                        surfacePoint(candidate, index, center);
                        const aboveClimb = Math.max(0, Math.abs(y - candidate[1]) - climb);
                        distance = aboveClimb * aboveClimb;
                    } else {
                        closestOnOutline(candidate, index, center);
                        distance = vec3.squaredDistance(candidate, center);
                    }
                    if (distance < min) {
                        min = distance;
                        nearest = index;
                        vec3.copy(out, candidate);
                    }
                }
            }
            return nearest;
        }

        function findNearestPoly(out: NearestPoly, center: Vec3, halfExtents: Vec3, filter: QueryFilter): boolean {
            const index = nearestPoly(out.position, center, halfExtents, filter);
            out.ref = index === -1 ? NO_REF : refs[index];
            return index !== -1;
        }

        function queryPolygons(out: RefList, bounds: Box3, filter: QueryFilter): number {
            const { includeFlags, excludeFlags, passes } = filter;
            const minX = bounds[0];
            const minY = bounds[1];
            const minZ = bounds[2];
            const maxX = bounds[3];
            const maxY = bounds[4];
            const maxZ = bounds[5];
            out.length = 0;
            const tileCount = collectTiles(bounds);
            for (let i = 0; i < tileCount; i++) {
                const tile = found[i];
                const tileX = tileBounds[tile * 6];
                const tileY = tileBounds[tile * 6 + 1];
                const tileZ = tileBounds[tile * 6 + 2];
                const endX = tileBounds[tile * 6 + 3];
                const endY = tileBounds[tile * 6 + 4];
                const endZ = tileBounds[tile * 6 + 5];
                const q = quantFactor[tile];
                const boxMin = pack(quantizeMin(minX, tileX, endX, q), quantizeMin(minZ, tileZ, endZ, q));
                const boxMax = pack(quantizeMax(maxX, tileX, endX, q), quantizeMax(maxZ, tileZ, endZ, q)) | GUARD;
                const boxY = pack(quantizeMax(maxY, tileY, endY, q), BV_LIMIT - quantizeMin(minY, tileY, endY, q)) | GUARD;
                let node = bvNodes[tile * 2];
                const end = bvNodes[tile * 2 + 1];
                while (node < end) {
                    const index = tree[node * BV + BV_INDEX];
                    const comparison =
                        (tree[node * BV + BV_MAX] - boxMin) &
                        (boxMax - tree[node * BV + BV_MIN]) &
                        (boxY - tree[node * BV + BV_Y]);
                    // Branches instead of a conditional step: the next node then doesn't wait for this comparison.
                    if ((comparison & GUARD) !== GUARD) {
                        if (index < 0) {
                            node -= index;
                            continue;
                        }
                    } else if (index >= 0 && canEnter(index, includeFlags, excludeFlags, passes)) {
                        pushRef(out, refs[index]);
                    }
                    node++;
                }
            }
            return out.length;
        }

        function getClosestPointOnPoly(out: ClosestPoint, ref: number, position: Vec3): boolean {
            const index = polyIndex(ref);
            if (index === -1) return false;
            out.isOverPoly = closestOnPoly(out.position, index, position);
            return true;
        }

        function getClosestPointOnPolyBoundary(out: Vec3, ref: number, position: Vec3): boolean {
            const index = polyIndex(ref);
            if (index === -1 || !isFiniteVec3(position)) return false;
            closestOnBoundary(out, index, position);
            return true;
        }

        function getPolyHeight(ref: number, position: Vec3): number | null {
            const index = polyIndex(ref);
            if (index === -1 || !isOverPoly(index, position)) return null;
            surfacePoint(candidate, index, position);
            return candidate[1];
        }

        function getPortalPoints(left: Vec3, right: Vec3, from: number, to: number): boolean {
            if (!hasNode(from) || !hasNode(to)) return false;
            const link = findLink(from >>> 1, to >>> 1);
            if (link === -1) return false;
            vec3.fromBuffer(left, lefts, link * 3);
            vec3.fromBuffer(right, rights, link * 3);
            return true;
        }

        function forEachLink(ref: number, visit: (ref: number) => void) {
            if (!hasNode(ref)) return;
            const first = ranges[(ref >>> 1) * 2];
            const end = first + ranges[(ref >>> 1) * 2 + 1];
            for (let link = first; link < end; link++) visit(refs[ends[link]]);
        }

        return {
            isOverPoly,
            surfacePoint,
            closestOnPoly,
            closestOnBoundary,
            nearestPoly,
            findNearestPoly,
            queryPolygons,
            getClosestPointOnPoly,
            getClosestPointOnPolyBoundary,
            getPolyHeight,
            getPortalPoints,
            forEachLink,
        };
    },
);

/**
 * Finds the polygon nearest to `center`, among those that touch the box of `halfExtents` around it. Returns whether there
 * is one.
 *
 * Polygons straight above or below that are within the walkable climb count as having no distance.
 */
export function findNearestPoly(out: NearestPoly, world: World, center: Vec3, halfExtents: Vec3, filter: QueryFilter): boolean {
    return loopsOf(navMeshOf(world)).closest.findNearestPoly(out, center, halfExtents, filter);
}

/** Finds the polygons whose bounds overlap a box. Returns how many. */
export function queryPolygons(out: RefList, world: World, bounds: Box3, filter: QueryFilter): number {
    return loopsOf(navMeshOf(world)).closest.queryPolygons(out, bounds, filter);
}

/** Finds the closest point on a polygon, including its height detail. Returns whether the reference is to a polygon. */
export function getClosestPointOnPoly(out: ClosestPoint, world: World, ref: number, position: Vec3): boolean {
    return loopsOf(navMeshOf(world)).closest.getClosestPointOnPoly(out, ref, position);
}

/**
 * The point itself with the height of the polygon when it is over the polygon, and otherwise the closest point on the
 * polygon edges. Unlike `getClosestPointOnPoly` this ignores the height detail of the edges. Returns whether the reference
 * is to a polygon.
 */
export function getClosestPointOnPolyBoundary(out: Vec3, world: World, ref: number, position: Vec3): boolean {
    return loopsOf(navMeshOf(world)).closest.getClosestPointOnPolyBoundary(out, ref, position);
}

/** The height of a polygon at a position, or `null` when the position isn't over the polygon. */
export function getPolyHeight(world: World, ref: number, position: Vec3): number | null {
    return loopsOf(navMeshOf(world)).closest.getPolyHeight(ref, position);
}

/**
 * Finds the end points of the portal between two connected nodes. For off-mesh connections, both are the end point of the
 * connection. Returns whether the nodes are connected.
 */
export function getPortalPoints(left: Vec3, right: Vec3, world: World, from: number, to: number): boolean {
    return loopsOf(navMeshOf(world)).closest.getPortalPoints(left, right, from, to);
}

/** Calls `visit` with the reference of every node that a node has a link to. */
export function forEachLink(world: World, ref: number, visit: (ref: number) => void) {
    loopsOf(navMeshOf(world)).closest.forEachLink(ref, visit);
}
