// The data of a nav mesh, and of the queries on it. A world has one nav mesh.
//
// What there are many of are entities of their own, see `shared/tables.ts`: their index is the row in their table. What a node or a
// tile is made of are several traits on the same entity, so that a query only has to know about the ones it uses. All nodes have
// the same traits, and so do all tiles.
//
// The Koota optimizer reads traits from files that import only packages, types, and files that import only packages themselves.

import { f64, i32, identifier, machine, relation, trait, u8 } from 'koota';
import { createFilter, type QueryFilter } from '../query/filter';
import type { RaycastResult } from '../query/raycast';
import type { StraightPath } from '../query/straight-path';
import type { RefList } from '../shared/lists';
import type { TileData } from './tile';

// --- nodes: the polygons and off-mesh connections that paths go through ---

export const NodeRef = trait({
    /** What queries call the node. It has a sequence number to tell when the node is replaced. -1 when it isn't in use. */
    ref: f64(-1),
    /** when it isn't in use, 1 plus the next one that isn't, or 0 */
    nextUnused: i32(0),
}).setStorage('table');

/** From a node to its tile, or to its `OffMeshConnection`. */
export const PartOf = relation({ exclusive: true });

/** What it is like to walk on a node, for query filters. */
export const Area = trait({
    area: i32(0),
    flags: i32(0),
}).setStorage('table');

/** The ways out of a node. */
export const NodeLinks = trait({
    /** the first `Links`, and how many there are */
    range: i32([0, 0]),
    /** how many there is space for */
    capacity: i32(0),
}).setStorage('table');

/** The outline of a node. An off-mesh connection has no corners. */
export const Polygon = trait({
    /** Its first row of `Points`, and how many corners there are. The extra points for height detail come after the corners. */
    corners: i32([0, 0]),
    /** the row of `Neighbours` for the first edge */
    neighbours: i32(0),
    /** twice the area */
    surface: f64(0),
}).setStorage('table');

/** The height detail of a polygon. */
export const Detail = trait({
    /** its first row of `Faces`, and the end */
    faces: i32([0, 0]),
    /** its first row of `OutlineEdges`, and the end */
    edges: i32([0, 0]),
}).setStorage('table');

/** A way from one node into another. */
export const Links = trait([
    {
        /** the node it leads to */
        to: i32(0),
        /** The edge, the side, and the start and end of the part of the edge it covers from 0 to 255, in a byte each. */
        edge: i32(0),
        /** where a path crosses over */
        position: f64([0, 0, 0]),
        /** the ends of the part of the edge it covers, or twice where an off-mesh connection starts or ends */
        left: f64([0, 0, 0]),
        right: f64([0, 0, 0]),
    },
]);

// --- the surface ---

/** A corner of a polygon, or an extra vertex for height detail. Every polygon has its own, so that they are in one place. */
export const Points = trait([
    {
        position: f64([0, 0, 0]),
    },
]);

/** A triangle with height detail. */
export const Faces = trait([
    {
        /** the first corner */
        corner: f64([0, 0, 0]),
        /** The ways to the second and to the third corner. Their x and z are negated when that makes the area positive. */
        toSecond: f64([0, 0, 0]),
        toThird: f64([0, 0, 0]),
        /** twice the area on the xz plane, or -1 for a triangle without one */
        area: f64(0),
        /** three points of its polygon, and the edge flags */
        points: u8([0, 0, 0, 0]),
    },
]);

/** An edge of a triangle in `Faces` that is on the outline of its polygon. */
export const OutlineEdges = trait([
    {
        start: f64([0, 0, 0]),
        /** the way from the start to the end */
        way: f64([0, 0, 0]),
        /** the squared length on the xz plane */
        lengthSqr: f64(0),
    },
]);

/** What is across an edge of a polygon. */
export const Neighbours = trait([
    {
        /** a node in the same tile, `NEI_WALL` or `NEI_EXTERNAL` */
        node: i32(0),
    },
]);

/**
 * A node of the bounding volume tree of a tile, in the order that a query visits them.
 *
 * A query reads all of a node at once, so this is a tuple, which Koota keeps next to each other.
 */
export const BvNodes = trait([
    {
        /**
         * `BV_MIN`, `BV_MAX`, `BV_Y` and `BV_INDEX` of `bv-tree.ts`. The index is the node for a leaf, or the negated number of rows to
         * skip past everything below this one.
         */
        packed: i32([0, 0, 0, 0]),
    },
]);

// --- tiles: the parts of a nav mesh that can be added and removed on their own ---

export const TilePosition = trait({
    x: i32(0),
    y: i32(0),
    /** there can be several tiles at a position, on different layers */
    layer: i32(0),
    /** increases with every tile that is added */
    order: f64(0),
}).setStorage('table');

/** For finding the polygons of a tile that touch a box. */
export const TileBounds = trait({
    bounds: f64([0, 0, 0, 0, 0, 0]),
    /** the units of the bounding volume tree per world unit */
    quantFactor: f64(0),
    /** its first row of `BvNodes`, and the end */
    bvNodes: i32([0, 0]),
    walkableClimb: f64(0),
}).setStorage('table');

/** Which rows a tile has. Those of `Points`, `Faces`, `OutlineEdges` and `Neighbours` are for all of its polygons together. */
export const TileRows = trait({
    /** the first `TileNodes`, and how many there are */
    polys: i32([0, 0]),
    /** where the other rows start */
    points: i32(0),
    faces: i32(0),
    edges: i32(0),
    neighbours: i32(0),
    /**
     * `TILE_IN_USE`, or 1 plus the next tile that isn't in use, or 0. The queries that visit every tile ask this, which takes V8
     * less than asking whether `TileSource.data` is `null`: that is in an array of objects.
     */
    nextUnused: i32(0),
}).setStorage('table');

/** `TileRows.nextUnused` of a tile that is in use. */
export const TILE_IN_USE = -1;

/** The node of a polygon of a tile. `PartOf` leads the other way. */
export const TileNodes = trait([
    {
        node: i32(0),
    },
]);

/** What a tile was made from. */
export const TileSource = trait({
    /** `null` when the tile isn't in use */
    data: (): TileData | null => null,
}).setStorage('table');

/** Finds the tiles at a position. See `positionKey` for the numbers. */
export const TileAt = identifier<number>({ exclusive: false });

/** Finds the `TileHistory` of a position and layer. */
export const TileKey = identifier();

/** What is left when a tile is removed, so that references to its polygons aren't valid for the tile that replaces it. */
export const TileHistory = trait({
    /** the last sequence number */
    sequence: -1,
}).setStorage('table');

// --- off-mesh connections ---

/** A way between two positions on the nav mesh, like a ladder or a jump. */
export const OffMeshConnection = trait({
    start: [0, 0, 0],
    end: [0, 0, 0],
    /** how far the end points can be from the nav mesh */
    radius: 0,
    /** whether agents can also go from the end to the start */
    bidirectional: false,
    flags: 0,
    area: 0,
    /** Increases with every connection that is added. This is the order they are attached in. */
    sequence: 0,
}).setStorage('table');

/** There is no polygon near one of the ends. */
export const Detached = trait();

/** Paths can go over the connection. */
export const Attached = trait({
    /** its node */
    node: -1,
    /** the polygons at both ends */
    startRef: -1,
    endRef: -1,
});

/** Whether an off-mesh connection is part of the nav mesh, which can change with every tile that is added or removed. */
export const Attachment = machine({
    states: { Detached, Attached },
    initial: Detached,
    transitions: { Detached: [Attached], Attached: [Detached] },
});

// --- building tiles ---

/** A box while the bounding volume tree of a tile is built. */
export const BvItems = trait([
    {
        bounds: f64([0, 0, 0, 0, 0, 0]),
        order: i32(0),
    },
]);

// --- searches ---

/**
 * A search through the nodes. The first one is for queries that are done right away, and the others are for path searches that are
 * spread out over time.
 *
 * Every search has `SearchPool.size` rows of `Visits`, `OpenVisits` and `VisitSlots`. Indices of visits are relative to the first one.
 */
export const Search = trait({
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
}).setStorage('table');

/** What a path search that is spread out over time looks for. */
export const PathGoal = trait<{
    startRef: number;
    endRef: number;
    end: () => [number, number, number];
    filter: () => QueryFilter;
    isAnyAngle: boolean;
}>({
    startRef: -1,
    endRef: -1,
    end: () => [0, 0, 0],
    filter: createFilter,
    isAnyAngle: false,
}).setStorage('table');

/** Nobody uses the search. */
export const Unused = trait();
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
    states: { Unused, Ready, InProgress, Complete, Unreachable, Failed },
    initial: Ready,
    transitions: {
        Unused: [Ready],
        Ready: [Unused, Ready, InProgress, Complete, Failed],
        InProgress: [Unused, Ready, InProgress, Complete, Unreachable, Failed],
        Complete: [Unused, Ready, InProgress, Complete, Failed],
        Unreachable: [Unused, Ready, InProgress, Complete, Failed],
        Failed: [Unused, Ready, InProgress, Complete, Failed],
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
        /** The reference of the node, only for sliced searches: the nav mesh can change in between, and use an index again. */
        ref: f64(0),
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

/** The visit for every node and side, plus `Search.base`. A node has four, see `Visits.state`. */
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

/** A tile that a query found. */
export const FoundTiles = trait([
    {
        tile: i32(0),
    },
]);

// --- world traits ---

/** `TileGrid` without tiles. */
export const emptyGrid = () => ({
    /** where tile (0, 0) starts */
    originX: 0,
    originY: 0,
    originZ: 0,
    /** the size of a tile along x */
    tileWidth: 0,
    /** the size of a tile along z */
    tileHeight: 0,
    /** contains every position that ever had a tile */
    minX: Number.POSITIVE_INFINITY,
    minY: Number.POSITIVE_INFINITY,
    maxX: Number.NEGATIVE_INFINITY,
    maxY: Number.NEGATIVE_INFINITY,
});

/** Where the tiles are. */
export const TileGrid = trait(emptyGrid).setStorage('table');

/** `RowsInUse` of an empty nav mesh. */
export const noRows = () => ({
    /** how many rows were ever used. There are only gaps where something was removed. */
    nodes: 0,
    tiles: 0,
    links: 0,
    polys: 0,
    points: 0,
    faces: 0,
    edges: 0,
    neighbours: 0,
    bvNodes: 0,
    /** 1 plus the first row that isn't used any more, or 0 */
    unusedNode: 0,
    unusedTile: 0,
    /** the next `TilePosition.order` and `OffMeshConnection.sequence` */
    tileOrder: 0,
    connectionSequence: 0,
});

/** Which rows of the tables are in use. */
export const RowsInUse = trait(noRows).setStorage('table');

export const SearchPool = trait(() => ({
    /** how many searches there are */
    count: 0,
    /** how many visits each of them has space for */
    size: 0,
})).setStorage('table');

/** What queries need for a moment. A filter can't start another query of the same kind in the same world. */
export type QueryScratch = { ray: RaycastResult; corners: StraightPath; visited: RefList; corridor: RefList };

export const QueryScratch = trait((): QueryScratch => {
    throw new Error('add a nav mesh with createNavMesh');
}).setStorage('table');
