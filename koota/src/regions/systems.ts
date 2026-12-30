import { system } from 'koota';
import { spreadDistancesBackwards } from '../compact-heightfield/distances';
import { OpenSpans, SpanScratch } from '../compact-heightfield/traits';
import { mergeLayers } from './layers';
import { mergeAndFilterRegions } from './merge';
import { reserveRegions } from './partition';
import { sweepRows } from './sweep';
import { Partition, SpanRegions } from './traits';
import { floodLevels } from './watershed';

/** Computes how far each span is from the border of its area, for `buildRegions`. */
export const buildDistanceField = system((world) => {
    const {
        count,
        columns: { area: areas, neighbours },
    } = world.get(OpenSpans)!;
    world.get(SpanRegions)!.resize(count);
    const { distance: target } = world.get(SpanRegions)!.columns;
    const { value: source } = world.get(SpanScratch)!.columns;
    source[0] = 0xffff;
    let previous = 0xffff;
    for (let i = 1; i < count; i++) {
        const area = areas[i];
        const left = neighbours[i << 2];
        const up = neighbours[(i << 2) + 1];
        const right = neighbours[(i << 2) + 2];
        const down = neighbours[(i << 2) + 3];
        const isConnected = +(((left - 1) | (up - 1) | (right - 1) | (down - 1)) >= 0);
        const otherAreas = (areas[left] ^ area) | (areas[up] ^ area) | (areas[right] ^ area) | (areas[down] ^ area);
        const current = -(isConnected & +(otherAreas === 0)) & 0xffff;
        const a = source[down] + 2;
        const b = source[neighbours[(left << 2) + 3]] + 3;
        const c = source[neighbours[(down << 2) + 2]] + 3;
        const rest = Math.min(Math.min(current, a), Math.min(b, c));
        const straight = (left === i - 1 ? previous : source[left]) + 2;
        previous = Math.min(straight, rest);
        source[i] = previous;
    }
    spreadDistancesBackwards(count, areas, neighbours, source);

    // Average each distance with its eight neighbours.
    let max = 0;
    for (let i = 1; i < count; i++) {
        const center = source[i];
        max = Math.max(max, center);
        if (center <= 2) {
            target[i] = center;
            continue;
        }
        // Missing neighbours are span 0, and they count as the span itself.
        source[0] = center;
        const a = neighbours[i << 2];
        const b = neighbours[(i << 2) + 1];
        const c = neighbours[(i << 2) + 2];
        const d = neighbours[(i << 2) + 3];
        const straight = source[a] + source[b] + source[c] + source[d];
        const diagonal =
            source[neighbours[(a << 2) + 1]] +
            source[neighbours[(b << 2) + 2]] +
            source[neighbours[(c << 2) + 3]] +
            source[neighbours[d << 2]];
        target[i] = ((center + straight + diagonal + 5.5) * (1 / 9)) | 0;
    }
    world.set(Partition, { maxDistance: max });
});

/** Partitions the walkable space into regions with watershed partitioning. */
export const buildRegions = system((world, borderSize: number, minRegionArea: number, mergeRegionArea: number) => {
    reserveRegions(world);
    floodLevels(world, borderSize);
    mergeAndFilterRegions(world, minRegionArea, mergeRegionArea);
});

/**
 * Partitions the walkable space into regions with monotone partitioning. Faster than `buildRegions` and never creates
 * overlapping regions, but the regions can be long and thin.
 */
export const buildRegionsMonotone = system((world, borderSize: number, minRegionArea: number, mergeRegionArea: number) => {
    reserveRegions(world);
    sweepRows(world, borderSize);
    mergeAndFilterRegions(world, minRegionArea, mergeRegionArea);
});

/** Partitions the walkable space into layers of regions that don't overlap. */
export const buildLayerRegions = system((world, borderSize: number, minRegionArea: number) => {
    reserveRegions(world);
    sweepRows(world, borderSize);
    mergeLayers(world, minRegionArea);
});
