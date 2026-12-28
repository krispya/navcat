import type { World } from 'koota';
import { overTables, reserve } from './tables';
import { SortItems } from './traits';

/** Runs up to one longer than this are sorted by insertion, before merging them. */
const RUN = 6;

/** Makes space to sort up to `count` items. */
export function reserveSort(world: World, count: number) {
    world.add(SortItems);
    reserve(world.get(SortItems)!, count);
}

/** Sorts items by a number, and keeps items with the same number in order. */
export const sorter = overTables([SortItems], ({ key: keys, otherKey: otherKeys, other: others }) => {
    // Comparing numbers that are next to each other is faster than looking up the number of every item.

    /** Sorts the items from `start` to `end` in `order` by number `key` of the `size` numbers that `source` has for each. */
    return function sort(order: Int32Array, start: number, end: number, source: Float64Array, size: number, key: number) {
        const count = end - start;
        // Items are often in order already: the half of a list that was sorted by the same number is.
        let isSorted = 1;
        let previous = Number.NEGATIVE_INFINITY;
        for (let i = 0; i < count; i++) {
            const value = source[order[start + i] * size + key];
            keys[i] = value;
            isSorted &= +(value >= previous);
            previous = value;
        }
        if (isSorted === 1) return;

        // The runs have nearly the same length, and there is a power of two of them. Then every merge is of two parts whose
        // lengths differ by at most one, which is what `mergeRuns` needs to merge from both ends at once.
        let shift = 0;
        while (count >> shift > RUN) shift++;
        const runs = 1 << shift;
        for (let r = 0; r < runs; r++) {
            const run = (r * count) >> shift;
            const runEnd = ((r + 1) * count) >> shift;
            for (let i = run + 1; i < runEnd; i++) {
                const value = keys[i];
                const item = order[start + i];
                let j = i - 1;
                while (j >= run && keys[j] > value) {
                    keys[j + 1] = keys[j];
                    order[start + j + 1] = order[start + j];
                    j--;
                }
                keys[j + 1] = value;
                order[start + j + 1] = item;
            }
        }

        // Every round merges pairs of parts from one set of columns into the other.
        let isInOrder = true;
        for (let width = 1; width < runs; width *= 2) {
            if (isInOrder) mergeRuns(keys, order, start, otherKeys, others, 0, width, runs, shift, count);
            else mergeRuns(otherKeys, others, 0, keys, order, start, width, runs, shift, count);
            isInOrder = !isInOrder;
        }
        if (isInOrder) return;
        for (let i = 0; i < count; i++) order[start + i] = others[i];
    };
});

export type Sort = ReturnType<typeof sorter>;

/** Merges every two parts of `width` runs. A part starts at item `(run * count) >> shift`. */
function mergeRuns(
    fromKeys: Float64Array,
    from: Int32Array,
    fromStart: number,
    toKeys: Float64Array,
    to: Int32Array,
    toStart: number,
    width: number,
    runs: number,
    shift: number,
    count: number,
) {
    for (let r = 0; r < runs; r += width * 2) {
        const run = (r * count) >> shift;
        const middle = ((r + width) * count) >> shift;
        const end = ((r + width * 2) * count) >> shift;
        if (!(fromKeys[middle - 1] > fromKeys[middle])) {
            for (let i = run; i < end; i++) {
                toKeys[i] = fromKeys[i];
                to[toStart + i] = from[fromStart + i];
            }
            continue;
        }
        // The first items of the result can be found from the start of both parts, and the last ones from their ends, without
        // reaching the end of a part: as many of each as the shorter part has. Both are done at the same time.
        const half = Math.min(middle - run, end - middle);
        let left = run;
        let right = middle;
        let lastLeft = middle - 1;
        let lastRight = end - 1;
        for (let i = 0; i < half; i++) {
            // Which one is less is hard to predict, so this selects it without a branch.
            const leftKey = fromKeys[left];
            const rightKey = fromKeys[right];
            const leftItem = from[fromStart + left];
            const rightItem = from[fromStart + right];
            const isRightLess = +(rightKey < leftKey);
            toKeys[run + i] = Math.min(leftKey, rightKey);
            to[toStart + run + i] = leftItem ^ ((leftItem ^ rightItem) & -isRightLess);
            right += isRightLess;
            left += 1 - isRightLess;

            const lastLeftKey = fromKeys[lastLeft];
            const lastRightKey = fromKeys[lastRight];
            const lastLeftItem = from[fromStart + lastLeft];
            const lastRightItem = from[fromStart + lastRight];
            const isLeftMore = +(lastRightKey < lastLeftKey);
            toKeys[end - 1 - i] = Math.max(lastLeftKey, lastRightKey);
            to[toStart + end - 1 - i] = lastRightItem ^ ((lastRightItem ^ lastLeftItem) & -isLeftMore);
            lastLeft -= isLeftMore;
            lastRight -= 1 - isLeftMore;
        }
        // With an odd number of items, the one in the middle is left.
        if (half * 2 < end - run) {
            const last = left <= lastLeft ? left : right;
            toKeys[run + half] = fromKeys[last];
            to[toStart + run + half] = from[fromStart + last];
        }
    }
}
