import type { Entity } from 'koota';
import { type Vec3, vec3 } from 'math';
import { NO_REF } from '../nav-mesh/nodes';
import type { NavMesh } from '../nav-mesh/tables';
import type { int } from '../shared/integers';
import type { QueryFilter } from './filter';

/**
 * Whether a filter lets a query enter a node.
 *
 * Takes the fields of the filter, which a query reads once before its loop. V8 reads the fields of an object again for every
 * item of a loop that has a call in it, because the call could have changed them.
 */
export function canEnter(
    navMesh: NavMesh,
    index: int,
    includeFlags: number,
    excludeFlags: number,
    passes: QueryFilter['passes'],
): boolean {
    const { world } = navMesh;
    const { flags: nodeFlags } = navMesh.areas;
    const { entity: refs } = navMesh.nodes;
    const flags = nodeFlags[index];
    if (((flags & includeFlags) === 0 && includeFlags !== 0) || (flags & excludeFlags) !== 0) return false;
    return passes === null || passes(world, refs[index] as Entity);
}

/** The cost of moving between two points in a node, with `cost` of the filter. The nodes before and after it can be -1. */
export function moveCost(
    navMesh: NavMesh,
    cost: QueryFilter['cost'],
    from: Vec3,
    to: Vec3,
    previous: number,
    current: int,
    next: number,
): number {
    const { world } = navMesh;
    const { entity: refs } = navMesh.nodes;
    if (cost === null) return vec3.distance(from, to);
    const before = previous === -1 ? NO_REF : (refs[previous] as Entity);
    const after = next === -1 ? NO_REF : (refs[next] as Entity);
    return cost(world, from, to, before, refs[current] as Entity, after);
}
