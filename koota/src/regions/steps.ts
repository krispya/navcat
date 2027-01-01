import type { BuildLogger } from '../build-log/actions';
import type { CompactHeightfield } from '../compact-heightfield/data';
import { spreadDistancesBackwards } from '../compact-heightfield/distances';
import type { int } from '../shared/integers';
import { resize } from '../shared/rows';
import { step } from '../shared/step';
import type { Partition } from './data';
import { mergeLayers } from './layers';
import { mergeAndFilterRegions } from './merge';
import { reserveRegions } from './partition';
import { sweepRows } from './sweep';
import { floodLevels } from './watershed';

/** Computes how far each span is from the border of its area, for `buildRegions`. */
export const buildDistanceField = step(function buildDistanceField(compact: CompactHeightfield, partition: Partition) {
    const {
        count,
        columns: { area: areas, neighbours },
    } = compact.openSpans;
    resize(partition.spanRegions, count);
    const { distance: target } = partition.spanRegions.columns;
    const { value: source } = compact.spanScratch.columns;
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
    partition.maxDistance = max;
});

/** Partitions the walkable space into regions with watershed partitioning. */
export const buildRegions = step(function buildRegions(
    log: BuildLogger,
    compact: CompactHeightfield,
    partition: Partition,
    borderSize: int,
    minRegionArea: int,
    mergeRegionArea: int,
) {
    reserveRegions(compact, partition);
    floodLevels(log, compact, partition, borderSize);
    mergeAndFilterRegions(log, compact, partition, minRegionArea, mergeRegionArea);
});

/**
 * Partitions the walkable space into regions with monotone partitioning. Faster than `buildRegions` and never creates
 * overlapping regions, but the regions can be long and thin.
 */
export const buildRegionsMonotone = step(function buildRegionsMonotone(
    log: BuildLogger,
    compact: CompactHeightfield,
    partition: Partition,
    borderSize: int,
    minRegionArea: int,
    mergeRegionArea: int,
) {
    reserveRegions(compact, partition);
    sweepRows(log, compact, partition, borderSize);
    mergeAndFilterRegions(log, compact, partition, minRegionArea, mergeRegionArea);
});

/** Partitions the walkable space into layers of regions that don't overlap. */
export const buildLayerRegions = step(function buildLayerRegions(
    log: BuildLogger,
    compact: CompactHeightfield,
    partition: Partition,
    borderSize: int,
    minRegionArea: int,
) {
    reserveRegions(compact, partition);
    sweepRows(log, compact, partition, borderSize);
    mergeLayers(compact, partition, minRegionArea);
});
