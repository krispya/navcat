import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { QueryFilter } from '../nav-mesh/filter';
import { nodeRow } from '../nav-mesh/nodes';
import { isFiniteVec3 } from '../shared/geometry';
import { createRefList, pushRef, type RefList } from '../shared/lists';
import { MAIN_SEARCH, openMemory } from './memory';
import { resetSearch, runAnyAngle, runSearch, startSearch, traceSearch, traceShortcuts } from './search';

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
    const memory = openMemory(world);
    const { navMesh } = memory;
    const { best: bests } = memory.searches;
    const { nodes } = out;
    nodes.length = 0;
    out.complete = false;
    const first = nodeRow(navMesh, startRef);
    const last = nodeRow(navMesh, endRef);
    if (first === -1 || last === -1 || !isFiniteVec3(start) || !isFiniteVec3(end)) return false;
    resetSearch(memory, MAIN_SEARCH);
    if (startRef === endRef) {
        pushRef(nodes, startRef);
        out.complete = true;
        return true;
    }

    startSearch(memory, MAIN_SEARCH, first, start, end);
    if (raycastDistance > 0) {
        runAnyAngle(memory, MAIN_SEARCH, filter, last, end, false, NO_LIMIT, raycastDistance);
        traceShortcuts(memory, nodes, MAIN_SEARCH, bests[MAIN_SEARCH], filter, false);
    } else {
        runSearch(memory, MAIN_SEARCH, filter, last, end, false, NO_LIMIT);
        traceSearch(memory, nodes, MAIN_SEARCH, bests[MAIN_SEARCH]);
    }
    out.complete = nodes.length > 0 && nodes.refs[nodes.length - 1] === endRef;
    return true;
}
