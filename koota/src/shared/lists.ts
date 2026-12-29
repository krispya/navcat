// Lists for the results of queries. They are plain records that belong to the caller, and keep their memory so that a query can
// fill them again without allocating.

import type { Entity } from 'koota';
import type { Vec3 } from 'math';

/** A list of nodes, which are entities. */
export type RefList = {
    /** has space for more than `length` */
    refs: Int32Array;
    length: number;
};

export function createRefList(): RefList {
    return { refs: new Int32Array(32), length: 0 };
}

export function pushRef(list: RefList, ref: number) {
    if (list.length === list.refs.length) growRefs(list, list.length + 1);
    list.refs[list.length++] = ref;
}

/** Makes space for `length` references. */
export function growRefs(list: RefList, length: number) {
    if (length > list.refs.length) list.refs = resized(list.refs, Math.max(length, list.refs.length * 2));
}

/** Replaces the contents with the first `length` of `refs`. */
export function setRefs(list: RefList, refs: ArrayLike<number>, length = refs.length) {
    list.length = 0;
    growRefs(list, length);
    for (let i = 0; i < length; i++) list.refs[i] = refs[i];
    list.length = length;
}

export function copyRefs(out: RefList, list: RefList) {
    setRefs(out, list.refs, list.length);
}

export function refsToArray(list: RefList): Entity[] {
    return Array.from(list.refs.subarray(0, list.length)) as Entity[];
}

/** A longer copy of a column. */
export function resized<T extends Float64Array | Int32Array | Uint8Array>(column: T, length: number): T {
    const result = new (column.constructor as new (length: number) => T)(length);
    result.set(column);
    return result;
}

export function isFiniteVec3(v: Vec3): boolean {
    // Anything that isn't finite makes the sum of the products NaN.
    return v[0] * 0 + v[1] * 0 + v[2] * 0 === 0;
}
