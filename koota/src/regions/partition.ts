// What the ways to partition the walkable space have in common.

import type { BuildLogger } from '../build-log/actions';
import type { CompactHeightfield } from '../compact-heightfield/data';
import { NULL_AREA } from '../input-mesh/data';
import type { int } from '../shared/integers';
import { reserve, resize } from '../shared/rows';
import { BORDER_REGION, MAX_REGIONS, type Partition } from './data';

export const NO_LIMIT = 0x7fffffff;
export const TOO_MANY_REGIONS = -1;

export function overflow(log: BuildLogger): Error {
    const message = 'the heightfield has too many regions, use smaller tiles';
    log.logError(message);
    return new Error(message);
}

/** Makes space for the regions of the spans of this build. */
export function reserveRegions(compact: CompactHeightfield, partition: Partition) {
    const { count } = compact.openSpans;
    resize(partition.spanRegions, count);
    reserve(partition.regionScratch, count);
    resize(partition.regionCounts, MAX_REGIONS);
}

/** Assigns the outermost `borderSize` cells on each side to a region each. Returns the next region id. */
export function paintBorders(compact: CompactHeightfield, borderSize: int, target: Int32Array | Uint16Array): number {
    if (borderSize === 0) return 1;
    const { width, height } = compact;
    const { first: cells } = compact.openCells.columns;
    const { area: areas } = compact.openSpans.columns;
    const paint = (x0: number, x1: number, z0: number, z1: number, region: number) => {
        for (let z = z0; z < z1; z++) {
            for (let i = cells[x0 + z * width]; i < cells[x1 + z * width]; i++) {
                if (areas[i] !== NULL_AREA) target[i] = region | BORDER_REGION;
            }
        }
    };
    const sizeX = Math.min(width, borderSize);
    const sizeZ = Math.min(height, borderSize);
    paint(0, sizeX, 0, height, 1);
    paint(width - sizeX, width, 0, height, 2);
    paint(0, width, 0, sizeZ, 3);
    paint(0, width, height - sizeZ, height, 4);
    return 5;
}
