import type { World } from 'koota';
import type { Vec3 } from 'math';
import { nodeLoops } from '../nav-mesh/nodes';
import { loopsOf, navMeshOf } from '../nav-mesh/tables';
import { Search } from '../nav-mesh/traits';
import { createRefList, isFiniteVec3, pushRef, type RefList } from '../shared/lists';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';
import { MAIN_SEARCH, searchLoops } from './search';

/** The nodes that a path goes through. */
export type NodePath = {
    nodes: RefList;
    /** Whether the path goes all the way to the end. If not, it goes to the node nearest to the end. */
    complete: boolean;
};

export function createNodePath(): NodePath {
    return { nodes: createRefList(), complete: false };
}

const NO_LIMIT = 0x7fffffff;

/** A search from start to end, as a loop over the columns of a world. */
export const nodePathLoops = overTables([Search], ({ best: bests }, world) => {
    const { hasNode } = nodeLoops(world);
    const { resetSearch, startSearch, runSearch, runAnyAngle, traceSearch, traceShortcuts } = searchLoops(world);

    function findNodePath(
        out: NodePath,
        startRef: number,
        endRef: number,
        start: Vec3,
        end: Vec3,
        filter: QueryFilter,
        raycastDistance: number,
    ): boolean {
        const { nodes } = out;
        nodes.length = 0;
        out.complete = false;
        if (!hasNode(startRef) || !hasNode(endRef) || !isFiniteVec3(start) || !isFiniteVec3(end)) return false;
        resetSearch(MAIN_SEARCH);
        if (startRef === endRef) {
            pushRef(nodes, startRef);
            out.complete = true;
            return true;
        }

        startSearch(MAIN_SEARCH, startRef >>> 1, start, end);
        if (raycastDistance > 0) {
            runAnyAngle(MAIN_SEARCH, filter, endRef >>> 1, end, false, NO_LIMIT, raycastDistance);
            traceShortcuts(nodes, MAIN_SEARCH, bests[MAIN_SEARCH], filter, false);
        } else {
            runSearch(MAIN_SEARCH, filter, endRef >>> 1, end, false, NO_LIMIT);
            traceSearch(nodes, MAIN_SEARCH, bests[MAIN_SEARCH]);
        }
        out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRef;
        return true;
    }

    return { findNodePath };
});

/**
 * Finds a path between two nodes. Returns `false` when a node reference or position isn't valid.
 *
 * Shortcuts across polygons are checked with raycasts up to `raycastDistance` long, which makes paths straighter and the
 * search slower. Use 0 to turn that off.
 */
export function findNodePath(
    out: NodePath,
    world: World,
    startRef: number,
    endRef: number,
    start: Vec3,
    end: Vec3,
    filter: QueryFilter,
    raycastDistance = 0,
): boolean {
    return loopsOf(navMeshOf(world)).nodePath.findNodePath(out, startRef, endRef, start, end, filter, raycastDistance);
}
