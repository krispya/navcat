import { type Vec3, vec3 } from 'math';
import { Area, NodeRef } from '../nav-mesh/traits';
import type { int } from '../shared/integers';
import { overTables } from '../shared/tables';
import type { QueryFilter } from './filter';

/** What a filter says about the nodes of a world. Nodes are indices. */
export const filterLoops = overTables([Area, NodeRef], ({ flags: nodeFlags }, { ref: refs }, world) => {
    /**
     * Whether a filter lets a query enter a node.
     *
     * Takes the fields of the filter, which a query reads once before its loop. V8 reads the fields of an object again for every
     * item of a loop that has a call in it, because the call could have changed them.
     */
    function canEnter(index: int, includeFlags: number, excludeFlags: number, passes: QueryFilter['passes']): boolean {
        const flags = nodeFlags[index];
        if (((flags & includeFlags) === 0 && includeFlags !== 0) || (flags & excludeFlags) !== 0) return false;
        return passes === null || passes(world, refs[index]);
    }

    /** The cost of moving between two points in a node, with `cost` of the filter. The nodes before and after it can be -1. */
    function moveCost(cost: QueryFilter['cost'], from: Vec3, to: Vec3, previous: number, current: int, next: number): number {
        if (cost === null) return vec3.distance(from, to);
        return cost(world, from, to, previous === -1 ? -1 : refs[previous], refs[current], next === -1 ? -1 : refs[next]);
    }

    return { canEnter, moveCost };
});
