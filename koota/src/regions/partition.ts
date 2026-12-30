// What the ways to partition the walkable space have in common.

import type { World } from 'koota';
import { buildLogActions } from '../build-log/actions';
import { CompactHeightfield, OpenCells, OpenSpans } from '../compact-heightfield/traits';
import { NULL_AREA } from '../input-mesh/config';
import { reserve } from '../shared/tables';
import { BORDER_REGION, MAX_REGIONS } from './config';
import { RegionCounts, RegionScratch, SpanRegions } from './traits';

export const NO_LIMIT = 0x7fffffff;
export const TOO_MANY_REGIONS = -1;

export function overflow(world: World): Error {
    const message = 'the heightfield has too many regions, use smaller tiles';
    buildLogActions(world).logError(message);
    return new Error(message);
}

/** Makes space for the regions of the spans of this build. */
export function reserveRegions(world: World) {
    const { count } = world.get(OpenSpans)!;
    world.get(SpanRegions)!.resize(count);
    reserve(world.get(RegionScratch)!, count);
    world.get(RegionCounts)!.resize(MAX_REGIONS);
}

/** Assigns the outermost `borderSize` cells on each side to a region each. Returns the next region id. */
export function paintBorders(world: World, borderSize: number, target: Int32Array | Uint16Array): number {
    if (borderSize === 0) return 1;
    const { width, height } = world.get(CompactHeightfield)!;
    const { first: cells } = world.get(OpenCells)!.columns;
    const { area: areas } = world.get(OpenSpans)!.columns;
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
