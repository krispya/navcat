import type { BuildLogger } from '../build-log/actions';
import type { CompactHeightfield } from '../compact-heightfield/data';
import { NULL_AREA } from '../input-mesh/data';
import type { int } from '../shared/integers';
import { BORDER_REGION, type Partition } from './data';
import { overflow, paintBorders, TOO_MANY_REGIONS } from './partition';

/** Marks a run of spans that has several regions above it. */
const SEVERAL = 0xffff;

/**
 * Assigns regions row by row: each run of connected spans continues the region above it when that is the only one, and the
 * region has no other run below it.
 */
export function sweepRows(log: BuildLogger, compact: CompactHeightfield, partition: Partition, borderSize: int) {
    const { width, height } = compact;
    const { queue: regionAbove, stack: sampleCounts } = partition.regionScratch.columns;
    const { spans: samplesBelow } = partition.regionCounts.columns;
    const { first: cells } = compact.openCells.columns;
    const { area: areas, neighbours } = compact.openSpans.columns;
    const {
        count: spanCount,
        columns: { region: regions },
    } = partition.spanRegions;
    regions.fill(0, 0, spanCount);
    let nextRegion = paintBorders(compact, borderSize, regions);

    if (width > borderSize * 2) {
        for (let z = borderSize; z < height - borderSize; z++) {
            nextRegion = sweepRow(cells[borderSize + z * width], cells[width - borderSize + z * width], nextRegion);
            if (nextRegion === TOO_MANY_REGIONS) throw overflow(log);
        }
    }
    partition.borderSize = borderSize;
    partition.maxRegions = nextRegion;

    /**
     * Assigns regions to the spans of a row, from `start` to `end`. Returns the next region id.
     *
     * The three passes over a row are one function, so that a row is one call.
     */
    function sweepRow(start: int, end: int, nextRegion: int): number {
        samplesBelow.fill(0, 0, nextRegion);

        // Number the runs of connected spans in the row, and store the numbers as their regions.
        let runs = 1;
        for (let i = start; i < end; i++) {
            const area = areas[i];
            if (area === NULL_AREA) continue;

            // Every value is read once, also the ones that are only needed sometimes.
            const left = neighbours[i << 2];
            const down = neighbours[(i << 2) + 3];
            const leftRegion = regions[left];
            const downRegion = regions[down];
            let run = areas[left] === area && (leftRegion & BORDER_REGION) === 0 ? leftRegion : 0;
            if (run === 0) {
                run = runs++;
                regionAbove[run] = 0;
                sampleCounts[run] = 0;
            }

            const region = areas[down] === area && (downRegion & BORDER_REGION) === 0 ? downRegion : 0;
            if (region !== 0) {
                const above = regionAbove[run];
                if (above === 0 || above === region) {
                    regionAbove[run] = region;
                    sampleCounts[run]++;
                    samplesBelow[region]++;
                } else {
                    regionAbove[run] = SEVERAL;
                }
            }
            regions[i] = run;
        }

        // Give each run the region above it when that is the only one and it has no other run below it, and a new region
        // otherwise. They replace the sample counts.
        for (let run = 1; run < runs; run++) {
            const region = regionAbove[run];
            if (region !== SEVERAL && region !== 0 && samplesBelow[region] === sampleCounts[run]) {
                sampleCounts[run] = region;
            } else {
                if (nextRegion === 0xffff) return TOO_MANY_REGIONS;
                sampleCounts[run] = nextRegion++;
            }
        }

        // Replace the numbers of the runs with their regions. Which spans have no run is hard to predict, so 0 stands for
        // itself here, and they are replaced like the others.
        sampleCounts[0] = 0;
        for (let i = start; i < end; i++) {
            const run = regions[i];
            if (run < runs) regions[i] = sampleCounts[run];
        }
        return nextRegion;
    }
}
