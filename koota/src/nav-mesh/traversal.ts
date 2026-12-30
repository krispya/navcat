import type { Entity, World } from 'koota';
import { type Vec3, vec3 } from 'math';
import type { int } from '../shared/integers';
import type { ColumnsOf } from '../shared/tables';
import type { QueryFilter } from './filter';
import { NO_REF } from './nodes';
import { Areas, Nodes } from './traits';

/**
 * Whether a filter lets a query enter a node.
 *
 * Takes the fields of the filter, which a query reads once before its loop. V8 reads the fields of an object again for every
 * item of a loop that has a call in it, because the call could have changed them. The tables are passed in for the same
 * reason: a query reads them from the world once, and a function this small stays small enough to become part of its loop.
 */
export function canEnter(
    world: World,
    areas: ColumnsOf<typeof Areas>,
    nodes: ColumnsOf<typeof Nodes>,
    index: int,
    includeFlags: number,
    excludeFlags: number,
    passes: QueryFilter['passes'],
): boolean {
    const flags = areas.flags[index];
    if (((flags & includeFlags) === 0 && includeFlags !== 0) || (flags & excludeFlags) !== 0) return false;
    return passes === null || passes(world, nodes.entity[index] as Entity);
}

/** `canEnter` for a single node, which reads the tables from the world. */
export function passesFilter(world: World, index: int, filter: QueryFilter): boolean {
    const { includeFlags, excludeFlags, passes } = filter;
    return canEnter(world, world.get(Areas)!.columns, world.get(Nodes)!.columns, index, includeFlags, excludeFlags, passes);
}

/** The cost of moving between two points in a node, with `cost` of the filter. The nodes before and after it can be -1. */
export function moveCost(
    world: World,
    nodes: ColumnsOf<typeof Nodes>,
    cost: QueryFilter['cost'],
    from: Vec3,
    to: Vec3,
    previous: number,
    current: int,
    next: number,
): number {
    if (cost === null) return vec3.distance(from, to);
    const refs = nodes.entity;
    const before = previous === -1 ? NO_REF : (refs[previous] as Entity);
    const after = next === -1 ? NO_REF : (refs[next] as Entity);
    return cost(world, from, to, before, refs[current] as Entity, after);
}
