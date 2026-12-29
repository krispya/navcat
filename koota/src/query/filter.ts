import type { Entity, World } from 'koota';
import type { Vec3 } from 'math';

/**
 * Decides where a query can go, and what it costs.
 *
 * Selecting nodes by their flags is fast. Use the functions for anything else.
 */
export type QueryFilter = {
    /** nodes need at least one of these flags, or 0 to allow nodes without flags */
    includeFlags: number;
    /** nodes can't have any of these flags */
    excludeFlags: number;
    /** Whether a node can be entered. Called for nodes with the right flags. */
    passes: ((world: World, ref: Entity) => boolean) | null;
    /**
     * The cost of moving between two points in the node `current`. The nodes before and after it are `NO_REF` when there are
     * none. The default is the distance.
     *
     * A path search needs this to be at least the distance to always find the cheapest path. Copy the points to keep them.
     */
    cost: ((world: World, from: Vec3, to: Vec3, previous: Entity, current: Entity, next: Entity) => number) | null;
};

export function createFilter(options: Partial<QueryFilter> = {}): QueryFilter {
    return {
        includeFlags: options.includeFlags ?? 0xffffffff | 0,
        excludeFlags: options.excludeFlags ?? 0,
        passes: options.passes ?? null,
        cost: options.cost ?? null,
    };
}

/** Nodes with any flag can be entered, and the cost is the distance. */
export const DEFAULT_FILTER: QueryFilter = createFilter();

/** Every node can be entered, and the cost is the distance. */
export const ANY_FILTER: QueryFilter = createFilter({ includeFlags: 0 });
