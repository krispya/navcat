import type { World } from 'koota';
import { type Vec3, vec3 } from 'math';
import { isPartial, nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { Links, NodeLinks, NodeRef, Points, Polygon } from '../nav-mesh/traits';
import type { int } from '../shared/integers';
import { createRefList, isFiniteVec3, pushRef, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';
import { filterLoops } from './filter-loops';

export type RaycastResult = {
    /** How far along the ray a wall was hit, from 0 to 1. `Number.MAX_VALUE` when the end was reached. */
    t: number;
    /** points away from the wall */
    hitNormal: Vec3;
    /** the edge of the last polygon that was hit, or -1 */
    hitEdge: number;
    /** the polygons the ray went through */
    path: RefList;
    /** the cost of moving along the ray, only for `raycastWithCosts` */
    pathCost: number;
};

export function createRaycastResult(): RaycastResult {
    return { t: 0, hitNormal: vec3.create(), hitEdge: -1, path: createRefList(), pathCost: 0 };
}

/** `t` when the end was reached. */
const REACHED = Number.MAX_VALUE;

const entered = vec3.create();
const reached = vec3.create();

function miss(out: RaycastResult): boolean {
    out.t = 0;
    out.hitEdge = -1;
    out.pathCost = 0;
    out.path.length = 0;
    vec3.zero(out.hitNormal);
    return false;
}

/** Moving in a straight line, as loops over the columns of a world. Nodes are indices, unless they are called `ref`. */
export const rayLoops = overTables(
    [NodeRef, Polygon, NodeLinks, Points, Links],
    (
        { ref: refs },
        { corners },
        { range: ranges },
        { position: points },
        { to: ends, edge: edges, left: lefts, right: rights },
        world,
    ) => {
        const { canEnter, moveCost } = filterLoops(world);
        const { hasNode, polyIndex } = nodeLoops(world);

        /**
         * Moves along the surface of the nav mesh in a straight line, until the end or a wall is reached. `previous` can
         * be -1.
         */
        function castRay(
            out: RaycastResult,
            start: int,
            from: Vec3,
            to: Vec3,
            filter: QueryFilter,
            withCosts: boolean,
            previous: number,
        ) {
            const { includeFlags, excludeFlags, passes, cost } = filter;
            const { path, hitNormal } = out;
            const startX = from[0];
            const startZ = from[2];
            const dirX = to[0] - startX;
            const dirZ = to[2] - startZ;
            let current = start;
            let t = 0;
            let total = 0;
            let edge = -1;
            vec3.zero(hitNormal);
            path.length = 0;
            if (withCosts) vec3.copy(entered, from);

            while (true) {
                const first = corners[current * 2] * 3;
                const cornersEnd = first + corners[current * 2 + 1] * 3;
                if (cornersEnd === first) break;

                // Clip the ray to the polygon.
                let tMin = 0;
                let tMax = 1;
                let exit = -1;
                let isOutside = false;
                let previousCorner = cornersEnd - 3;
                let px = points[previousCorner];
                let pz = points[previousCorner + 2];
                for (let corner = first; corner < cornersEnd; corner += 3) {
                    const cx = points[corner];
                    const cz = points[corner + 2];
                    const edgeX = cx - px;
                    const edgeZ = cz - pz;
                    const n = edgeZ * (startX - px) - edgeX * (startZ - pz);
                    const d = dirZ * edgeX - dirX * edgeZ;
                    if (Math.abs(d) < 1e-6) {
                        if (n < 0) isOutside = true;
                    } else {
                        // The ray enters the polygon through some edges and leaves through others, which is hard to predict. So
                        // instead of branching, this pushes the crossing out of the way of the bound that it isn't for.
                        const crossing = n / d;
                        const isEntering = +(d < 0);
                        tMin = Math.max(tMin, crossing * isEntering);
                        const leaving = crossing + 1e300 * isEntering;
                        exit ^= (exit ^ previousCorner) & -+(leaving < tMax);
                        tMax = Math.min(tMax, leaving);
                    }
                    previousCorner = corner;
                    px = cx;
                    pz = cz;
                }
                // Not in the polygon at all: report how far it got before.
                if (isOutside || tMin > tMax) break;

                t = Math.max(t, tMax);
                pushRef(path, refs[current]);
                if (exit === -1) {
                    edge = -1;
                    t = REACHED;
                    if (withCosts) total += moveCost(cost, entered, to, previous, current, -1);
                    break;
                }
                edge = (exit - first) / 3;

                let next = -1;
                const linksEnd = ranges[current * 2] + ranges[current * 2 + 1];
                for (let link = ranges[current * 2]; ; link++) {
                    // Finds the next link in a loop without calls, because V8 checks the arrays again after every call.
                    while (link < linksEnd && (edges[link] & 0xff) !== edge) link++;
                    if (link >= linksEnd) break;
                    const packed = edges[link];
                    const neighbour = ends[link];
                    if (corners[neighbour * 2 + 1] === 0 || !canEnter(neighbour, includeFlags, excludeFlags, passes)) continue;
                    if (isPartial(packed)) {
                        // The link covers a part of the edge: check that the ray goes through it.
                        const axis = ((packed >>> 8) & 3) === 0 ? 2 : 0;
                        const left = lefts[link * 3 + axis];
                        const right = rights[link * 3 + axis];
                        const v = axis === 0 ? startX + dirX * tMax : startZ + dirZ * tMax;
                        if (v < Math.min(left, right) || v > Math.max(left, right)) continue;
                    }
                    next = neighbour;
                    break;
                }

                if (next === -1 || withCosts) {
                    const a = exit;
                    const b = exit + 3 === cornersEnd ? first : exit + 3;
                    const edgeX = points[b] - points[a];
                    const edgeZ = points[b + 2] - points[a + 2];
                    reached[0] = startX + dirX * t;
                    reached[1] = from[1] + (to[1] - from[1]) * t;
                    reached[2] = startZ + dirZ * t;
                    if (next === -1) {
                        hitNormal[0] = edgeZ;
                        hitNormal[2] = -edgeX;
                        vec3.normalize(hitNormal, hitNormal);
                        if (withCosts) total += moveCost(cost, entered, reached, previous, current, -1);
                        break;
                    }
                    // Use the height of the edge where it is crossed.
                    const along =
                        edgeX * edgeX > edgeZ * edgeZ ? (reached[0] - points[a]) / edgeX : (reached[2] - points[a + 2]) / edgeZ;
                    reached[1] = points[a + 1] + (points[b + 1] - points[a + 1]) * along;
                    total += moveCost(cost, entered, reached, previous, current, next);
                    vec3.copy(entered, reached);
                }
                previous = current;
                current = next;
            }
            out.t = t;
            out.hitEdge = edge;
            out.pathCost = total;
        }

        function raycast(out: RaycastResult, startRef: number, start: Vec3, end: Vec3, filter: QueryFilter): boolean {
            const index = polyIndex(startRef);
            if (index === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) return miss(out);
            castRay(out, index, start, end, filter, false, -1);
            return out.t === REACHED;
        }

        function raycastWithCosts(
            out: RaycastResult,
            startRef: number,
            start: Vec3,
            end: Vec3,
            filter: QueryFilter,
            previousRef: number,
        ): boolean {
            const index = polyIndex(startRef);
            if (index === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) return miss(out);
            const previous = hasNode(previousRef) ? previousRef >>> 1 : -1;
            castRay(out, index, start, end, filter, true, previous);
            return out.t === REACHED;
        }

        return { castRay, raycast, raycastWithCosts };
    },
);

/**
 * Moves along the surface of the nav mesh in a straight line, until the end or a wall is reached. Returns whether the end
 * was reached.
 *
 * The height of the end position is ignored. Meant for short distances.
 */
export function raycast(
    out: RaycastResult,
    world: World,
    startRef: number,
    start: Vec3,
    end: Vec3,
    filter: QueryFilter,
): boolean {
    return loopsOf(navMeshOf(world)).ray.raycast(out, startRef, start, end, filter);
}

/**
 * Like `raycast`, and adds up the cost of moving along the ray. `previousRef` is the node before the start, for filters
 * whose cost depends on it, or -1.
 */
export function raycastWithCosts(
    out: RaycastResult,
    world: World,
    startRef: number,
    start: Vec3,
    end: Vec3,
    filter: QueryFilter,
    previousRef: number,
): boolean {
    return loopsOf(navMeshOf(world)).ray.raycastWithCosts(out, startRef, start, end, filter, previousRef);
}
