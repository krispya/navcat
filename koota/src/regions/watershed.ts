import type { BuildLogger } from '../build-log/actions';
import type { CompactHeightfield } from '../compact-heightfield/data';
import { NULL_AREA } from '../input-mesh/data';
import type { int } from '../shared/integers';
import { resize } from '../shared/rows';
import { BORDER_REGION, type Partition } from './data';
import { NO_LIMIT, overflow, paintBorders, TOO_MANY_REGIONS } from './partition';

const EXPAND_ITERATIONS = 8;
const MIN_LEVELS = 1024;
/** Leftover spans are sorted in between the others every time this many levels of 2 were processed. */
const SORT_INTERVAL = 8;

/**
 * While partitioning, every span has a label: the region it was assigned to in the low 16 bits, and the distance from where
 * that region started in the high ones.
 */
const REGION_MASK = 0xffff;
const DISTANCE_SHIFT = 16;

/** Assigns regions by growing them from the spans that are the furthest from a border, one level of distance after another. */
export function floodLevels(log: BuildLogger, compact: CompactHeightfield, partition: Partition, borderSize: int) {
    const { maxDistance } = partition;

    // Sort the spans without a region by level, which is half of their distance. The spans of a level are the ones from
    // `starts[level + 1]` to `starts[level]` at the start of `queue`, so that the highest level comes first.
    const firstLevel = ((maxDistance + 1) >> 1) - 1;
    // The first level includes the spans with the maximum distance.
    const lastLevel = Math.max(0, firstLevel);
    // There are few levels, so this makes space for more than needed.
    const levels = partition.distanceLevels;
    resize(levels, 0);
    resize(levels, Math.max(MIN_LEVELS, lastLevel + 2));
    const {
        count: spanCount,
        columns: { area: areas, neighbours },
    } = compact.openSpans;
    const { region: regions, distance: distances } = partition.spanRegions.columns;
    const {
        count: capacity,
        columns: { label: labels, queue, changes, stack },
    } = partition.regionScratch;
    const { start: starts, next } = levels.columns;
    labels.fill(0, 0, spanCount);
    let nextRegion = paintBorders(compact, borderSize, labels);
    for (let i = 1; i < spanCount; i++) {
        if (areas[i] !== NULL_AREA && labels[i] === 0) starts[Math.min(lastLevel, distances[i] >> 1)]++;
    }
    for (let level = lastLevel; level >= 0; level--) starts[level] += starts[level + 1];
    next.set(starts.subarray(1, lastLevel + 2));
    for (let i = 1; i < spanCount; i++) {
        if (areas[i] !== NULL_AREA && labels[i] === 0) queue[next[Math.min(lastLevel, distances[i] >> 1)]++] = i;
    }

    // The other two lists in `queue`: the spans that are being worked on, and the ones that didn't get a region before.
    let open = capacity;
    let leftover = capacity * 2;
    let leftoverLength = 0;
    for (let level = firstLevel; level >= 0; level--) {
        const count = addUnlabeled(open, 0, starts[level + 1], starts[level]);
        let length = addUnlabeled(open, count, leftover, leftover + leftoverLength);
        if ((firstLevel - level) % SORT_INTERVAL === 0 && length > count) queue.subarray(open, open + length).sort();

        // Grow the existing regions before starting new ones.
        length = expandRegions(level > 0 ? EXPAND_ITERATIONS : NO_LIMIT, open, length);
        nextRegion = startRegions(open, length, level * 2, nextRegion);
        if (nextRegion === TOO_MANY_REGIONS) throw overflow(log);
        [open, leftover] = [leftover, open];
        leftoverLength = length;
    }

    // Only the last level's leftovers can still be unassigned. Skip those that just started a region.
    const length = addUnlabeled(open, 0, leftover, leftover + leftoverLength);
    expandRegions(NO_LIMIT, open, length);
    for (let i = 1; i < spanCount; i++) regions[i] = labels[i];
    partition.borderSize = borderSize;
    partition.maxRegions = nextRegion;

    /**
     * Appends the spans from `start` to `end` of `queue` that have no label to the list at `target`, which has `length` spans.
     * Returns the new length.
     */
    function addUnlabeled(target: int, length: int, start: int, end: int): number {
        for (let k = start; k < end; k++) {
            const i = queue[k];
            if (labels[i] === 0) queue[target + length++] = i;
        }
        return length;
    }

    /** Starts a region at every span of a list that still has no label. Returns the next region id. */
    function startRegions(open: int, length: int, level: int, nextRegion: int): number {
        for (let k = open; k < open + length; k++) {
            const i = queue[k];
            if (labels[i] !== 0 || !floodRegion(i, level, nextRegion)) continue;
            if (nextRegion === 0xffff) return TOO_MANY_REGIONS;
            nextRegion++;
        }
        return nextRegion;
    }

    /**
     * Fills a new region from `start`, over connected spans that are at most 2 levels lower. Returns false when it only
     * contains spans that touch another region.
     */
    function floodRegion(start: int, level: int, region: int): boolean {
        const area = areas[start];
        const minDistance = Math.max(0, level - 2);
        let count = 0;
        let top = 0;
        labels[start] = region;
        stack[top++] = start;
        while (top > 0) {
            const i = stack[--top];
            if (touchesOtherRegion(i, area, region)) {
                labels[i] = 0;
                continue;
            }
            count++;
            for (let k = i << 2; k < (i << 2) + 4; k++) {
                const n = neighbours[k];
                if (areas[n] !== area || distances[n] < minDistance || (labels[n] & REGION_MASK) !== 0) continue;
                labels[n] = region;
                stack[top++] = n;
            }
        }
        return count > 0;
    }

    function touchesOtherRegion(i: int, area: int, region: int): boolean {
        for (let dir = 0; dir < 4; dir++) {
            const a = neighbours[(i << 2) + dir];
            if (areas[a] !== area) continue;
            const r = labels[a] & REGION_MASK;
            if ((r & BORDER_REGION) !== 0) continue;
            if (r !== 0 && r !== region) return true;
            const b = neighbours[(a << 2) + ((dir + 1) & 3)];
            if (areas[b] !== area) continue;
            const diagonal = labels[b] & REGION_MASK;
            if (diagonal !== 0 && diagonal !== region) return true;
        }
        return false;
    }

    /**
     * Grows regions into the spans of a list, one ring per iteration. Removes the spans that got a region from the list, and
     * returns its new length.
     */
    function expandRegions(maxIterations: int, open: int, length: int): number {
        for (let iteration = 0; iteration < maxIterations && length > 0; iteration++) {
            const kept = findRing(open, length);
            // Each span that wasn't kept is in `changes`, followed by its label.
            const changed = (length - kept) * 2;
            length = kept;
            if (changed === 0) break;
            // Applied afterwards, so that the result doesn't depend on the order of the spans.
            for (let k = 0; k < changed; k += 2) labels[changes[k]] = changes[k + 1];
        }
        return length;
    }

    /** Moves the spans next to a region from a list to `changes`. Returns the new length of the list. */
    function findRing(open: int, length: int): number {
        let changed = 0;
        let kept = open;
        for (let k = open; k < open + length; k++) {
            const i = queue[k];
            const area = areas[i];
            let region = 0;
            let distance = 0xffff;
            for (let dir = 0; dir < 4; dir++) {
                const n = neighbours[(i << 2) + dir];
                const label = labels[n];
                const r = label & REGION_MASK;
                if (r === 0 || (r & BORDER_REGION) !== 0 || areas[n] !== area) continue;
                const d = (label >>> DISTANCE_SHIFT) + 2;
                if (d < distance) {
                    region = r;
                    distance = d;
                }
            }
            if (region === 0) {
                queue[kept++] = i;
            } else {
                changes[changed++] = i;
                changes[changed++] = region | (distance << DISTANCE_SHIFT);
            }
        }
        return kept - open;
    }
}
