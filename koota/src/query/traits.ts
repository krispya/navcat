// What queries on a nav mesh keep: searches through its nodes, and memory that is used again.
//
// The Koota optimizer reads traits from files that import only packages, types, and files that import only packages themselves.

import { f64, i32, machine, trait } from 'koota';
import { vec3 } from 'math';
import { createFilter } from '../nav-mesh/filter';

// --- searches ---

/**
 * A search through the nodes. The first one is for queries that are done right away, and the others belong to a `PathSearch`.
 *
 * Every search has `SearchPool.size` rows of `Visits`, `OpenVisits` and `VisitSlots`. Indices of visits are relative to the first one.
 */
export const Searches = trait([
    {
        /** the first `Visits`, `OpenVisits` and `VisitSlots` */
        first: i32(0),
        /** how many visits there are */
        count: i32(0),
        /** how many of them are open */
        openCount: i32(0),
        /** what the visits of this search are numbered from in `VisitSlots`. Smaller numbers are from earlier searches. */
        base: i32(1),
        /** the visit nearest to the end so far, and its estimated distance */
        best: i32(-1),
        bestHeuristic: f64(Number.POSITIVE_INFINITY),
        /** how many nodes it visited the last time that it ran */
        iterations: i32(0),
        /** see `takeRow` */
        nextUnused: i32(0),
    },
]);

/** A path search that is spread out over time, and what it looks for. Where it can go is in its `PathFilter`. */
export const PathSearch = trait({
    /** its row in `Searches` */
    row: i32(-1),
    startRef: i32(-1),
    endRef: i32(-1),
    end: f64(vec3.create()),
    isAnyAngle: false,
});

/** Where the paths of an agent or of a path search can go. A filter has functions, so it is stored as the object it is. */
export const PathFilter = trait(createFilter);

/** It can be started, or the path was taken from it. */
export const Ready = trait();
/** It has to be updated until it is in another state. */
export const InProgress = trait();
/** It reached the end. */
export const Complete = trait();
/** The end can't be reached. The path goes as near as possible. */
export const Unreachable = trait();
/** The start or the end doesn't exist, maybe because the nav mesh changed. */
export const Failed = trait();

/** How far along a path search is. */
export const SearchState = machine({
    states: { Ready, InProgress, Complete, Unreachable, Failed },
    initial: Ready,
    transitions: {
        Ready: [Ready, InProgress, Complete, Failed],
        InProgress: [Ready, InProgress, Complete, Unreachable, Failed],
        Complete: [Ready, InProgress, Complete, Failed],
        Unreachable: [Ready, InProgress, Complete, Failed],
        Failed: [Ready, InProgress, Complete, Failed],
    },
});

/**
 * A node that was reached by a search. A polygon can be visited once for each side of the tile it is entered through, and once from
 * inside the tile.
 */
export const Visits = trait([
    {
        /** where the node was entered */
        position: f64([0, 0, 0]),
        /** the cost of getting there */
        cost: f64(0),
        /** the cost plus the estimated cost to the end */
        total: f64(0),
        /** The entity of the node, only for sliced searches: the nav mesh can change in between, and use a row again. */
        ref: i32(0),
        /** the row of the node */
        node: i32(0),
        /** the visit it was reached from, or -1 */
        parent: i32(0),
        /** which side of the tile the polygon was entered through: 0-3, or 0 from inside the tile */
        state: i32(0),
        /** `OPEN`, `CLOSED` and `PARENT_DETACHED` */
        flags: i32(0),
    },
]);

/** The open visits, as a binary heap that keeps the totals next to each other. */
export const OpenVisits = trait([
    {
        total: f64(0),
        visit: i32(0),
    },
]);

/** The visit for every node and side, plus `Searches.base`. A node has four, see `Visits.state`. */
export const VisitSlots = trait([
    {
        visit: i32(0),
    },
]);

/** A part of an edge that leads to another tile. They are ordered along the edge. */
export const Openings = trait([
    {
        /** from 0 to 255 */
        min: i32(0),
        max: i32(0),
        /** the node it leads to, or -1 */
        to: i32(0),
    },
]);

// --- world traits ---

/** How much space the searches have. */
export const SearchPool = trait({
    /** how many searches there is space for */
    count: 0,
    /** how many visits each of them has space for */
    size: 0,
});

/** Which rows of `Searches` are in use, like `NodesInUse`. */
export const SearchesInUse = trait({ count: 0, unused: 0 });
