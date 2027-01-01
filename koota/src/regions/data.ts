import { createRows, i32, u8, u16 } from '../shared/rows';

/** Set on the ids of regions that belong to the border of a tile. */
export const BORDER_REGION = 0x8000;
/** The region of a polygon that was made from several ones. */
export const MULTIPLE_REGIONS = 0;

/** Region ids have 16 bits. */
export const MAX_REGIONS = 0x10000;

/** Makes how the walkable space is divided into regions. */
export function createPartition() {
    return {
        /** how many cells on each side belong to the border of the tile */
        borderSize: 0,
        /** the largest `spanRegions.distance` */
        maxDistance: 0,
        /** the largest `spanRegions.region` */
        maxRegions: 0,
        /** The region of each of the open spans. The one that stands for a missing neighbour has none. */
        spanRegions: createRows({
            /** the region it is in, or 0 */
            region: u16,
            /** the distance to the nearest border of its area */
            distance: u16,
        }),
        /** What there is to know about each of the open spans while they are partitioned. There can be more of these than spans. */
        regionScratch: createRows({
            /** the region it was assigned to, and how far that has spread */
            label: i32,
            /** three lists of spans one after the other, each with space for all of them */
            queue: [i32, 3],
            /** pairs of a span and its new label */
            changes: [i32, 2],
            /** a list of spans */
            stack: i32,
        }),
        /** The open spans of a level, which is half of their distance, for watershed partitioning. They are in `regionScratch.queue`. */
        distanceLevels: createRows({
            start: i32,
            /** where the next one goes while they are sorted */
            next: i32,
        }),
        /** What there is to count about a region, by its id. */
        regionCounts: createRows({
            spans: i32,
            /** an open span in it, or on its outline */
            start: i32,
            /** the id it gets */
            newId: u16,
        }),
        /** A region while small ones are merged, by the id that it had first. */
        regions: createRows({
            /** changes when it is merged into another one, and is 0 when it is removed */
            id: i32,
            spanCount: i32,
            area: u8,
            isVisited: u8,
            /** it is above itself somewhere */
            overlaps: u8,
            touchesBorder: u8,
            /** the neighbouring regions, in order around the contour */
            connections: (): number[] => [],
            /** the regions above or below this one */
            floors: (): number[] => [],
            /** the regions that were merged into this one */
            members: (): number[] => [],
            /** the regions that have this one as a neighbour or floor */
            referrers: (): number[] => [],
        }),
    };
}

export type Partition = ReturnType<typeof createPartition>;
