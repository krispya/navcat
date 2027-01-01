import { createRows, f64, i32 } from '../shared/rows';
import { reserveSort, type SortColumns, sort } from '../shared/sort';

/** A box per polygon while the bounding volume tree of a tile is built. Every tile uses the same memory. */
export const bvItems = createRows({
    bounds: [f64, 6],
    order: i32,
});

/**
 * Integers per node in `TileData.bvTree`. Bounds are whole numbers of 15 bits, with two of them in every integer: the minimum x
 * and z, the maximum x and z, and the minimum y with how far the maximum y is below the limit.
 */
export const BV = 4;
export const BV_MIN = 0;
/** has the guard bits set */
export const BV_MAX = 1;
export const BV_Y = 2;
/** the polygon for a leaf, or the negated number of nodes to skip past everything below this one */
export const BV_INDEX = 3;
/** The largest number in the bounds. */
export const BV_LIMIT = 0x7fff;
/**
 * The bit above each number. With this set in `a`, `a - b` compares both numbers at once: the bit stays set when the
 * number in `a` isn't less than the one in `b`.
 */
export const GUARD = 0x80008000 | 0;

export function pack(low: number, high: number): number {
    return low | (high << 16);
}

/**
 * Builds a bounding volume tree over the boxes in `bvItems`, in traversal order.
 *
 * Queries round their box to whole numbers, so rounding the bounds of the nodes doesn't change what overlaps.
 */
export function buildBvTree(): Int32Array {
    const { count, columns } = bvItems;
    if (count === 0) return new Int32Array(0);
    const nodes = new Int32Array((count * 2 - 1) * BV);
    const { bounds, order } = columns;
    for (let i = 0; i < count; i++) order[i] = i;
    const scratch = reserveSort(count);
    if (count === 1) writeLeaf(nodes, 0, bounds, 0);
    else subdivide(nodes, 0, bounds, order, 0, count, scratch);
    return nodes;
}

/**
 * Writes the nodes for the boxes from `start` to `end` in `order`, from index `node`. Returns the index after the last one. There
 * have to be at least two boxes.
 */
function subdivide(
    nodes: Int32Array,
    node: number,
    boxes: Float64Array,
    order: Int32Array,
    start: number,
    end: number,
    scratch: SortColumns,
): number {
    let minX = Number.POSITIVE_INFINITY;
    let minY = Number.POSITIVE_INFINITY;
    let minZ = Number.POSITIVE_INFINITY;
    let maxX = Number.NEGATIVE_INFINITY;
    let maxY = Number.NEGATIVE_INFINITY;
    let maxZ = Number.NEGATIVE_INFINITY;
    for (let i = start; i < end; i++) {
        const b = order[i] * 6;
        minX = Math.min(minX, boxes[b]);
        minY = Math.min(minY, boxes[b + 1]);
        minZ = Math.min(minZ, boxes[b + 2]);
        maxX = Math.max(maxX, boxes[b + 3]);
        maxY = Math.max(maxY, boxes[b + 4]);
        maxZ = Math.max(maxZ, boxes[b + 5]);
    }
    nodes[node + BV_MIN] = pack(limit(Math.ceil(minX)), limit(Math.ceil(minZ)));
    nodes[node + BV_MAX] = pack(limit(Math.floor(maxX)), limit(Math.floor(maxZ))) | GUARD;
    nodes[node + BV_Y] = pack(limit(Math.ceil(minY)), BV_LIMIT - limit(Math.floor(maxY)));

    // Split in half along the longest axis.
    const sizeX = maxX - minX;
    const sizeY = maxY - minY;
    const sizeZ = maxZ - minZ;
    let axis = sizeY > sizeX ? 1 : 0;
    if (sizeZ > (axis === 1 ? sizeY : sizeX)) axis = 2;
    // Two thirds of the nodes are a leaf or right above two of them. Those don't need a call each, or a sort.
    if (end - start === 2) {
        const first = order[start];
        const second = order[start + 1];
        const isSwapped = boxes[second * 6 + axis] < boxes[first * 6 + axis];
        writeLeaf(nodes, node + BV, boxes, isSwapped ? second : first);
        writeLeaf(nodes, node + BV * 2, boxes, isSwapped ? first : second);
        nodes[node + BV_INDEX] = -3;
        return node + BV * 3;
    }
    sort(scratch, order, start, end, boxes, 6, axis);
    const middle = start + ((end - start) >> 1);
    let next = node + BV * 2;
    if (middle - start === 1) writeLeaf(nodes, node + BV, boxes, order[start]);
    else next = subdivide(nodes, node + BV, boxes, order, start, middle, scratch);
    // The second half has at least two boxes.
    next = subdivide(nodes, next, boxes, order, middle, end, scratch);
    nodes[node + BV_INDEX] = -((next - node) / BV);
    return next;
}

/** The node of a single box. */
function writeLeaf(nodes: Int32Array, node: number, boxes: Float64Array, item: number) {
    const b = item * 6;
    nodes[node + BV_MIN] = pack(limit(Math.ceil(boxes[b])), limit(Math.ceil(boxes[b + 2])));
    nodes[node + BV_MAX] = pack(limit(Math.floor(boxes[b + 3])), limit(Math.floor(boxes[b + 5]))) | GUARD;
    nodes[node + BV_Y] = pack(limit(Math.ceil(boxes[b + 1])), BV_LIMIT - limit(Math.floor(boxes[b + 4])));
    nodes[node + BV_INDEX] = item;
}

function limit(value: number): number {
    return Math.max(0, Math.min(BV_LIMIT, value));
}
