import type { CompactHeightfield } from '../compact-heightfield/data';
import type { int } from '../shared/integers';
import { BORDER_REGION, type Partition } from './data';
import { addFloor, compressRegionIds, findStacks, type RegionColumns, resetRegions } from './merge';

/** Merges regions into layers that don't overlap, and removes the small ones. */
export function mergeLayers(compact: CompactHeightfield, partition: Partition, minRegionArea: int) {
    const count = partition.maxRegions + 1;
    const regions = resetRegions(partition, count);
    const { id, area, spanCount, touchesBorder, connections, floors } = regions;
    id.fill(0, 0, count);
    findLayerConnections(compact, partition, regions, count);

    // Merge regions into layers, nearest first, as long as they don't overlap the rest of the layer.
    let nextLayer = 1;
    const queue: number[] = [];
    for (let layer = 1; layer < count; layer++) {
        if (id[layer] !== 0) continue;
        id[layer] = nextLayer;
        queue.length = 0;
        queue.push(layer);
        for (const region of queue) {
            for (const neighbour of connections[region]) {
                if (id[neighbour] !== 0 || area[neighbour] !== area[region] || floors[layer].includes(neighbour)) continue;
                queue.push(neighbour);
                id[neighbour] = nextLayer;
                for (const floor of floors[neighbour]) addFloor(floors[layer], floor);
                spanCount[layer] += spanCount[neighbour];
                spanCount[neighbour] = 0;
                touchesBorder[layer] |= touchesBorder[neighbour];
            }
        }
        nextLayer++;
    }

    // Remove small layers.
    const { newId: isRemoved } = partition.regionCounts.columns;
    isRemoved.fill(0, 0, nextLayer);
    for (let r = 0; r < count; r++) {
        if (spanCount[r] > 0 && spanCount[r] < minRegionArea && touchesBorder[r] === 0) isRemoved[id[r]] = 1;
    }
    for (let r = 0; r < count; r++) if (isRemoved[id[r]] !== 0) id[r] = 0;
    compressRegionIds(partition, regions, count);
}

/** Finds the size, the neighbours and the floors of each region. */
function findLayerConnections(compact: CompactHeightfield, partition: Partition, regions: RegionColumns, count: number) {
    const { width, height } = compact;
    const { first: cells } = compact.openCells.columns;
    const { area: areas, neighbours } = compact.openSpans.columns;
    const { region: ids } = partition.spanRegions.columns;
    const { queue } = partition.regionScratch.columns;
    const { spans: regionCounts, start: regionStarts } = partition.regionCounts.columns;
    const { connections, floors, touchesBorder } = regions;
    const capacity = partition.regionScratch.count;
    regionCounts.fill(0, 0, count);
    let edges = 0;
    let stacks = 0;
    for (let z = 0; z < height; z++) {
        edges = findRegionEdges(
            ids,
            neighbours,
            queue,
            regionCounts,
            regionStarts,
            cells[z * width],
            cells[(z + 1) * width],
            edges,
        );
        stacks = findStacks(cells, ids, queue, z * width, (z + 1) * width, capacity, stacks);
    }
    for (let id = 1; id < count; id++) {
        regions.spanCount[id] = regionCounts[id];
        if (regionCounts[id] > 0) regions.area[id] = areas[regionStarts[id]];
    }

    for (let k = 0; k < edges; k++) {
        const i = queue[k];
        const id = ids[i];
        if (id === 0 || id >= count) continue;
        for (let dir = 0; dir < 4; dir++) {
            const n = ids[neighbours[i * 4 + dir]];
            if (n === id || n === 0) continue;
            if (n < count && !connections[id].includes(n)) connections[id].push(n);
            if ((n & BORDER_REGION) !== 0) touchesBorder[id] = 1;
        }
    }

    // The regions above and below each other, where a cell has several spans.
    for (let k = capacity; k < capacity + stacks; k++) {
        const cell = queue[k];
        const end = cells[cell + 1];
        for (let i = cells[cell]; i < end; i++) {
            const id = ids[i];
            if (id === 0 || id >= count) continue;
            for (let j = i + 1; j < end; j++) {
                const floor = ids[j];
                if (floor === id || floor === 0 || floor >= count) continue;
                addFloor(floors[id], floor);
                addFloor(floors[floor], id);
            }
        }
    }
}

/**
 * Counts the spans of each region and stores the last span of each in `regionCounts.start`. Appends the spans that have another
 * region next to them to the `count` ones at the start of `queue`. Returns the new count.
 */
function findRegionEdges(
    regions: Uint16Array,
    neighbours: Int32Array,
    queue: Int32Array,
    regionCounts: Int32Array,
    regionStarts: Int32Array,
    start: int,
    end: int,
    count: int,
): number {
    for (let i = start; i < end; i++) {
        const id = regions[i];
        regionCounts[id]++;
        regionStarts[id] = i;
        const a = regions[neighbours[i << 2]];
        const b = regions[neighbours[(i << 2) + 1]];
        const c = regions[neighbours[(i << 2) + 2]];
        const d = regions[neighbours[(i << 2) + 3]];
        const isEdge =
            (+(a !== id) & +(a !== 0)) | (+(b !== id) & +(b !== 0)) | (+(c !== id) & +(c !== 0)) | (+(d !== id) & +(d !== 0));
        if (isEdge !== 0) queue[count++] = i;
    }
    return count;
}
