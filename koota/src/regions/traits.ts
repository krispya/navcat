import { i32, trait, u8, u16 } from 'koota';

/** Set on the ids of regions that belong to the border of a tile. */
export const BORDER_REGION = 0x8000;
/** The region of a polygon that was made from several ones. */
export const MULTIPLE_REGIONS = 0;

/** Region ids have 16 bits. */
export const MAX_REGIONS = 0x10000;

/** How the walkable space is divided into regions. */
export const Partition = trait({
    /** how many cells on each side belong to the border of the tile */
    borderSize: 0,
    /** the largest `SpanRegions.distance` */
    maxDistance: 0,
    /** the largest `SpanRegions.region` */
    maxRegions: 0,
});

/** The region of each of the `OpenSpans`. The one that stands for a missing neighbour has none. */
export const SpanRegions = trait([
    {
        /** the region it is in, or 0 */
        region: u16(0),
        /** the distance to the nearest border of its area */
        distance: u16(0),
    },
]);

/** What there is to know about each of the `OpenSpans` while they are partitioned. There can be more of these than spans. */
export const RegionScratch = trait([
    {
        /** the region it was assigned to, and how far that has spread */
        label: i32(0),
        /** three lists of spans one after the other, each with space for all of them */
        queue: i32([0, 0, 0]),
        /** pairs of a span and its new label */
        changes: i32([0, 0]),
        /** a list of spans */
        stack: i32(0),
    },
]);

/** The open spans of a level, which is half of their distance, for watershed partitioning. They are in `RegionScratch.queue`. */
export const DistanceLevels = trait([
    {
        start: i32(0),
        /** where the next one goes while they are sorted */
        next: i32(0),
    },
]);

/** What there is to count about a region, by its id. */
export const RegionCounts = trait([
    {
        spans: i32(0),
        /** an open span in it, or on its outline */
        start: i32(0),
        /** the id it gets */
        newId: u16(0),
    },
]);

/** A region while small ones are merged, by the id that it had first. */
export const Regions = trait([
    {
        /** changes when it is merged into another one, and is 0 when it is removed */
        id: i32(0),
        spanCount: i32(0),
        area: u8(0),
        isVisited: u8(0),
        /** it is above itself somewhere */
        overlaps: u8(0),
        touchesBorder: u8(0),
        /** the neighbouring regions, in order around the contour */
        connections: (): number[] => [],
        /** the regions above or below this one */
        floors: (): number[] => [],
        /** the regions that were merged into this one */
        members: (): number[] => [],
        /** the regions that have this one as a neighbour or floor */
        referrers: (): number[] => [],
    },
]);
