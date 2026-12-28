// The Koota optimizer reads traits from files that only import packages.

import { f64, i32, trait } from 'koota';

/** What the sort of `sort.ts` keeps about the items it sorts. */
export const SortItems = trait([
    {
        /** what to sort by */
        key: f64(0),
        /** the other side of a merge */
        otherKey: f64(0),
        other: i32(0),
    },
]);
