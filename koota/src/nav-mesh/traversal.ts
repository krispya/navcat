import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import type { int } from '../shared/integers';
import type { QueryFilter } from './filter';
import { NO_REF } from './nodes';
import { Areas, Nodes } from './traits';

/**
 * Whether a filter lets a query enter a node.
 *
 * Takes the fields of the filter, which a query reads once before its loop. V8 reads the fields of an object again for every
 * item of a loop that has a call in it, because the call could have changed them.
 */
export function canEnter(
    world: World,
    index: int,
    includeFlags: number,
    excludeFlags: number,
    passes: QueryFilter['passes'],
): boolean {
    const { flags: nodeFlags } = world.get(Areas)!.columns;
    const { entity: refs } = world.get(Nodes)!.columns;
    const flags = nodeFlags[index];
    if (((flags & includeFlags) === 0 && includeFlags !== 0) || (flags & excludeFlags) !== 0) return false;
    return passes === null || passes(world, refs[index] as Entity);
}

/** The cost of moving between two points in a node, with `cost` of the filter. The nodes before and after it can be -1. */
export function moveCost(
    world: World,
    cost: QueryFilter['cost'],
    from: Vec3,
    to: Vec3,
    previous: number,
    current: int,
    next: number,
): number {
    const { entity: refs } = world.get(Nodes)!.columns;
    if (cost === null) return vec3.distance(from, to);
    const before = previous === -1 ? NO_REF : (refs[previous] as Entity);
    const after = next === -1 ? NO_REF : (refs[next] as Entity);
    return cost(world, from, to, before, refs[current] as Entity, after);
}
