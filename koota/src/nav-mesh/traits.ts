// The data of a nav mesh. A world has one nav mesh.
//
// What others refer to is an entity: a node, a tile or an off-mesh connection. It lives as long as the thing itself, so a reference to
// one that is gone isn't valid for what replaces it. An entity holds its own data, except for what queries read at every step,
// which is much faster by row: all of a node, and the bounds of a tile. Those are in tables of the world, and the entity knows its
// row there, see `rows.ts`. Nothing keeps a row for longer than the entity it belongs to.
//
// The Koota optimizer reads traits from files that import only packages, types, and files that import only packages themselves.

import { f64, i32, identifier, machine, relation, trait, u8 } from 'koota';
import { vec3 } from 'math';
import type { TileData } from './tile-data';

// --- nodes: the polygons and off-mesh connections that paths go through ---

/** A node, which queries call by its entity. */
export const Node = trait({
    /** its row in `Nodes` */
    row: i32(-1),
});

/**
 * What there is to know about each node. A search goes from node to node through all of the nav mesh, and it reads this by
 * row because that is much faster than by entity.
 */
export const Nodes = trait([
    {
        /** -1 when the row isn't in use */
        entity: i32(-1),
        /** see `takeRow` */
        nextUnused: i32(0),
        /** what it is like to walk on the node, for query filters */
        area: i32(0),
        flags: i32(0),
        /** the first of its `Links`, which are the ways out of it, and how many there are */
        links: i32([0, 0]),
        /** how many links there is space for */
        linkCapacity: i32(0),
        /**
         * Its first row of `Points`, and how many corners there are. The extra points for height detail come after the corners.
         * An off-mesh connection has no corners.
         */
        corners: i32([0, 0]),
        /** the row of `Neighbours` for the first edge */
        neighbours: i32(0),
        /** twice the area of the polygon */
        surface: f64(0),
        /** its first row of `Faces`, which are its height detail, and the end */
        faces: i32([0, 0]),
        /** its first row of `OutlineEdges`, and the end */
        edges: i32([0, 0]),
    },
]);

/** From a node to its `Tile`, or to its `OffMeshConnection`. */
export const PartOf = relation({ exclusive: true });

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

/** A tile, which holds what it was made from. */
export const Tile = trait({
    /** its row in `Tiles` */
    row: i32(-1),
    x: i32(0),
    y: i32(0),
    /** there can be several tiles at a position, on different layers */
    layer: i32(0),
    data: (): TileData | null => null,
});

/**
 * What a query reads about every tile that it touches, which is faster by row than by entity. Tiles are visited in the order of
 * their rows, and a row is used again after its tile was removed.
 */
export const Tiles = trait([
    {
        /** -1 when the row isn't in use */
        entity: i32(-1),
        /** see `takeRow` */
        nextUnused: i32(0),
        /** increases with every tile that is added */
        order: f64(0),
        bounds: f64([0, 0, 0, 0, 0, 0]),
        /** the units of the bounding volume tree per world unit */
        quantFactor: f64(0),
        walkableClimb: f64(0),
        /** its first row of `BvNodes`, and the end */
        bvNodes: i32([0, 0]),
    },
]);

/** Which rows a tile has. Those of `Points`, `Faces`, `OutlineEdges` and `Neighbours` are for all of its polygons together. */
export const TileRows = trait({
    /** the first `TileNodes`, and how many there are */
    firstPoly: i32(0),
    polyCount: i32(0),
    /** where the other rows start */
    points: i32(0),
    faces: i32(0),
    edges: i32(0),
    neighbours: i32(0),
});

/** The row of the node of each polygon of a tile. `PartOf` leads the other way. */
export const TileNodes = trait([
    {
        node: i32(0),
    },
]);

/** A tile that `collectTiles` found, by its row. */
export const FoundTiles = trait([
    {
        tile: i32(0),
    },
]);

/** Finds the tiles at a position. See `positionKey` for the numbers. */
export const TileAt = identifier<number>({ exclusive: false });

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
});

/** There is no polygon near one of the ends. */
export const Detached = trait();

/** Paths can go over the connection. */
export const Attached = trait({
    /** its node */
    node: i32(-1),
    /** the polygons at both ends */
    startRef: i32(-1),
    endRef: i32(-1),
});

/** Whether an off-mesh connection is part of the nav mesh, which can change with every tile that is added or removed. */
export const Attachment = machine({
    states: { Detached, Attached },
    initial: Detached,
    transitions: { Detached: [Attached], Attached: [Detached] },
});

// --- world traits ---

/** Where the tiles are. */
export const TileGrid = trait({
    /** where tile (0, 0) starts */
    origin: vec3.create(),
    /** the size of a tile along x */
    tileWidth: 0,
    /** the size of a tile along z */
    tileHeight: 0,
    /** the positions that contain every one that ever had a tile */
    min: [Number.POSITIVE_INFINITY, Number.POSITIVE_INFINITY],
    max: [Number.NEGATIVE_INFINITY, Number.NEGATIVE_INFINITY],
    /** increases when the nav mesh is replaced */
    revision: 0,
});

/** Which rows of `Nodes` are in use, see `takeRow`. */
export const NodesInUse = trait({
    /** how many rows were ever used. There are only gaps where something was removed. */
    count: 0,
    /** 1 plus the row that was released last, or 0 */
    unused: 0,
});

/** Which rows of `Tiles` are in use, like `NodesInUse`. */
export const TilesInUse = trait({ count: 0, unused: 0 });

/** How many rows of the other tables were ever used. There are only gaps where something was removed. */
export const RowsInUse = trait({
    links: 0,
    polys: 0,
    points: 0,
    faces: 0,
    edges: 0,
    neighbours: 0,
    bvNodes: 0,
    /** the next `TilePositions.order` and `OffMeshConnection.sequence` */
    tileOrder: 0,
    connectionSequence: 0,
});

// --- making a tile: what `createTile` needs for a moment ---

/** A box while the bounding volume tree of a tile is built. */
export const BvItems = trait([
    {
        bounds: f64([0, 0, 0, 0, 0, 0]),
        order: i32(0),
    },
]);

/** Finds polygon edges by their lower vertex. There is one for every vertex. */
export const VertexEdges = trait([
    {
        /** 1 plus the first `PolyEdges` that goes from it to a higher one, or 0 */
        first: i32(0),
    },
]);

/** An edge of a polygon while its neighbour is looked for. */
export const PolyEdges = trait([
    {
        /**
         * The higher vertex, 1 plus the next edge from the same lower vertex or 0, the polygon, and whether its neighbour was
         * found. They are next to each other because a search reads all of them of one edge after the other.
         */
        edge: i32([0, 0, 0, 0]),
    },
]);
