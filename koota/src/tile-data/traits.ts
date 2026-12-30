import { f64, i32, trait } from 'koota';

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
