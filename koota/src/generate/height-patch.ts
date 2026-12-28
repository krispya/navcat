import type { World } from 'koota';
import type { int } from '../shared/integers';
import { overTables } from '../shared/tables';
import { DIR_X, DIR_Z, MULTIPLE_REGIONS } from './common';
import { warn } from './logs';
import { Cells, HeightPatch, HeightSeeds, MeshPolyVertices, MeshVertices, OpenSpans, PatchCells } from './traits';

export const UNSET_HEIGHT = 0xffff;

/** The sizes of what the patch is cut from: the grid with its border, and how wide the border is. */
export type PatchSource = { gridWidth: number; gridHeight: number; borderSize: number };

/** The cells to look for the nearest span in, around a vertex. */
const NEARBY = [
    [0, 0],
    [-1, -1],
    [0, -1],
    [1, -1],
    [1, 0],
    [1, 1],
    [0, 1],
    [-1, 1],
    [-1, 0],
];

/** How far the neighbours of a cell are in `PatchCells`. */
const OFFSETS = [-1, 0, 1, 0];

/** The traits that `heightPatch` needs, for loops that call it. */
export const PATCH_TRAITS = [Cells, OpenSpans, MeshVertices, MeshPolyVertices, HeightPatch, PatchCells, HeightSeeds] as const;

/** The heights around one polygon. */
export const heightPatch = overTables(
    PATCH_TRAITS,
    (
        { open: cells },
        { y, region: regions, neighbours },
        { position: vertices },
        { vertex: polys },
        patch,
        { height: heights },
        { cell: seedCells, span: seedSpans },
        world: World,
    ) => {
        /** Gets the heights around the polygon that has `count` vertices from `start` on in `MeshPolyVertices`. */
        function fillPatch(start: int, count: int, region: int, { gridWidth, gridHeight, borderSize }: PatchSource) {
            let minX = gridWidth;
            let maxX = 0;
            let minZ = gridHeight;
            let maxZ = 0;
            for (let i = start; i < start + count; i++) {
                const v = polys[i] * 3;
                minX = Math.min(minX, vertices[v]);
                maxX = Math.max(maxX, vertices[v]);
                minZ = Math.min(minZ, vertices[v + 2]);
                maxZ = Math.max(maxZ, vertices[v + 2]);
            }
            patch.x[0] = Math.max(0, minX - 1);
            patch.z[0] = Math.max(0, minZ - 1);
            patch.width[0] = Math.min(gridWidth, maxX + 1) - patch.x[0];
            patch.height[0] = Math.min(gridHeight, maxZ + 1) - patch.z[0];
            OFFSETS[1] = patch.width[0] + 2;
            OFFSETS[3] = -OFFSETS[1];
            reset();
            // Polygons made from several regions can't be filled by region.
            let seeds = region === MULTIPLE_REGIONS ? -1 : fillRegion(region, gridWidth, borderSize);
            if (seeds === -1) seeds = seedCenter(start, count, gridWidth, borderSize);
            extend(seeds);
        }

        function reset() {
            const stride = patch.width[0] + 2;
            const size = stride * (patch.height[0] + 2);
            heights.fill(UNSET_HEIGHT, 0, size);
            // The cells around the patch. A loop over the few cells of a row is faster than another call of `fill`.
            const last = size - stride;
            for (let i = 0; i < stride; i++) {
                heights[i] = 0;
                heights[last + i] = 0;
            }
            for (let i = stride; i < last; i += stride) {
                heights[i] = 0;
                heights[i + stride - 1] = 0;
            }
        }

        /** The index of a cell in `PatchCells`. */
        function indexOf(x: int, z: int): number {
            return x + 1 + (z + 1) * (patch.width[0] + 2);
        }

        function contains(x: int, z: int): boolean {
            return x >= 0 && z >= 0 && x < patch.width[0] && z < patch.height[0];
        }

        /** Fills in the heights of a region. Returns the number of seeds, or -1 when the region has no spans here. */
        function fillRegion(region: int, gridWidth: int, borderSize: int): number {
            const width = patch.width[0];
            const height = patch.height[0];
            const stride = width + 2;
            // Where the row starts in `Cells` and in `PatchCells`. These, and where the cell is in both, count up with the
            // loops: that is less to do per cell than to work them out from x and z.
            let rowStart = patch.x[0] + borderSize + (patch.z[0] + borderSize) * gridWidth;
            let rowIndex = indexOf(0, 0);
            let hasHeights = false;
            let count = 0;
            for (let z = 0; z < height; z++) {
                const rowEnd = rowStart + width;
                let index = rowIndex;
                let i = cells[rowStart];
                // The spans of a cell end where those of the next one start.
                for (let cell = rowStart + 1; cell <= rowEnd; cell++) {
                    const end = cells[cell];
                    for (; i < end; i++) {
                        if (regions[i] !== region) continue;
                        heights[index] = y[i];
                        hasHeights = true;
                        // Continue from the spans next to another region.
                        if (
                            regions[neighbours[i * 4]] !== region ||
                            regions[neighbours[i * 4 + 1]] !== region ||
                            regions[neighbours[i * 4 + 2]] !== region ||
                            regions[neighbours[i * 4 + 3]] !== region
                        ) {
                            seedCells[count] = index;
                            seedSpans[count++] = i;
                        }
                        break;
                    }
                    i = end;
                    index++;
                }
                rowStart += gridWidth;
                rowIndex += stride;
            }
            return hasHeights ? count : -1;
        }

        /**
         * Spreads the heights outwards from the seeds to the rest of the patch: a cell next to a seed gets the height of the
         * span next to the seed's, and becomes a seed, when it has no height yet and there is such a span.
         *
         * Which cells are new is hard to predict, so this does without a branch: it always writes a height and a seed. For a
         * cell that isn't new, that is the height it has, and a seed after the last one, which the next seed replaces.
         *
         * The four directions are written out, in the order of `OFFSETS`. V8 would look up the distance of every neighbour
         * in that array, and a function per direction was slower.
         */
        function extend(count: int) {
            const stride = patch.width[0] + 2;
            for (let head = 0; head < count; head++) {
                const cell = seedCells[head];
                const i = seedSpans[head] * 4;

                // towards -x
                const left = cell - 1;
                const n0 = neighbours[i];
                const h0 = heights[left];
                const isNew0 = +(h0 === UNSET_HEIGHT) & +(n0 !== 0);
                heights[left] = h0 ^ ((h0 ^ y[n0]) & -isNew0);
                seedCells[count] = left;
                seedSpans[count] = n0;
                count += isNew0;

                // towards +z
                const up = cell + stride;
                const n1 = neighbours[i + 1];
                const h1 = heights[up];
                const isNew1 = +(h1 === UNSET_HEIGHT) & +(n1 !== 0);
                heights[up] = h1 ^ ((h1 ^ y[n1]) & -isNew1);
                seedCells[count] = up;
                seedSpans[count] = n1;
                count += isNew1;

                // towards +x
                const right = cell + 1;
                const n2 = neighbours[i + 2];
                const h2 = heights[right];
                const isNew2 = +(h2 === UNSET_HEIGHT) & +(n2 !== 0);
                heights[right] = h2 ^ ((h2 ^ y[n2]) & -isNew2);
                seedCells[count] = right;
                seedSpans[count] = n2;
                count += isNew2;

                // towards -z
                const down = cell - stride;
                const n3 = neighbours[i + 3];
                const h3 = heights[down];
                const isNew3 = +(h3 === UNSET_HEIGHT) & +(n3 !== 0);
                heights[down] = h3 ^ ((h3 ^ y[n3]) & -isNew3);
                seedCells[count] = down;
                seedSpans[count] = n3;
                count += isNew3;
            }
        }

        /**
         * Fills in the height at the center of the polygon, by walking there from one of its vertices. Returns the number of seeds.
         */
        function seedCenter(start: int, count: int, gridWidth: int, borderSize: int): number {
            let seeds = seedNearestSpan(start, count, gridWidth, borderSize);
            if (seeds === 0) {
                warn(world, 'buildPolyMeshDetail: no walkable space near a polygon');
                return 0;
            }

            let centerX = 0;
            let centerZ = 0;
            for (let i = start; i < start + count; i++) {
                centerX += vertices[polys[i] * 3];
                centerZ += vertices[polys[i] * 3 + 2];
            }
            centerX = Math.floor(centerX / count) - patch.x[0];
            centerZ = Math.floor(centerZ / count) - patch.z[0];

            // Depth first, because simplified outlines can block the direct way. Heights that are still unset mark the cells
            // that weren't visited.
            const stride = patch.width[0] + 2;
            const center = contains(centerX, centerZ) ? indexOf(centerX, centerZ) : -1;
            let cell = 0;
            let i = 0;
            while (true) {
                if (seeds === 0) {
                    warn(world, 'buildPolyMeshDetail: found no way to the center of a polygon');
                    break;
                }
                seeds--;
                cell = seedCells[seeds];
                i = seedSpans[seeds];
                if (cell === center) break;

                // Push the direction towards the center last, to try it first.
                const x = (cell % stride) - 1;
                const z = Math.floor(cell / stride) - 1;
                const direct = x === centerX ? (centerZ > z ? 1 : 3) : centerX > x ? 2 : 0;
                for (let k = 0; k < 4; k++) {
                    const dir = k === 3 ? direct : k === direct ? 3 : k;
                    const n = neighbours[i * 4 + dir];
                    const next = cell + OFFSETS[dir];
                    if (n === 0 || heights[next] !== UNSET_HEIGHT) continue;
                    heights[next] = 0;
                    seedCells[seeds] = next;
                    seedSpans[seeds++] = n;
                }
            }

            reset();
            heights[cell] = y[i];
            seedCells[0] = cell;
            seedSpans[0] = i;
            return 1;
        }

        /** Makes the span closest to a vertex of the polygon a seed. Returns the number of seeds, which is 0 when there is none. */
        function seedNearestSpan(start: int, count: int, gridWidth: int, borderSize: int): number {
            let seeds = 0;
            let best = UNSET_HEIGHT;
            for (let i = start; i < start + count; i++) {
                const v = polys[i] * 3;
                for (const [dx, dz] of NEARBY) {
                    const x = vertices[v] + dx;
                    const z = vertices[v + 2] + dz;
                    if (!contains(x - patch.x[0], z - patch.z[0])) continue;
                    const cell = x + borderSize + (z + borderSize) * gridWidth;
                    for (let span = cells[cell]; span < cells[cell + 1]; span++) {
                        const distance = Math.abs(vertices[v + 1] - y[span]);
                        if (distance >= best) continue;
                        best = distance;
                        seedCells[0] = indexOf(x - patch.x[0], z - patch.z[0]);
                        seedSpans[0] = span;
                        seeds = 1;
                        if (distance === 0) return seeds;
                    }
                }
            }
            return seeds;
        }

        /**
         * The height at a position, or else the best one in the nearest ring of cells that has any. The one closest to `y` is
         * preferred.
         */
        function heightAt(x: number, y: number, z: number, inverseCellSize: number, cellHeight: number, radius: int): number {
            const cx = Math.max(0, Math.min(patch.width[0] - 1, Math.floor(x * inverseCellSize + 0.01) - patch.x[0]));
            const cz = Math.max(0, Math.min(patch.height[0] - 1, Math.floor(z * inverseCellSize + 0.01) - patch.z[0]));
            const direct = heights[indexOf(cx, cz)];
            // Nearly every cell has a height. The search around the others is a function of its own, to keep this one small
            // enough for V8 to put it into the loops that call it. A call would make an object of every number it passes.
            return direct !== UNSET_HEIGHT ? direct : heightNearby(cx, cz, y, cellHeight, radius);
        }

        /** The height that is closest to `y` in the nearest ring of cells around a cell that has any. */
        function heightNearby(cx: int, cz: int, y: number, cellHeight: number, radius: int): number {
            for (let ring = 1; ring <= radius; ring++) {
                let best = UNSET_HEIGHT;
                let bestDistance = Number.POSITIVE_INFINITY;
                // Start next to the lower right corner and go up.
                let dx = ring;
                let dz = 1 - ring;
                let dir = 1;
                for (let step = 0; step < ring * 8; step++) {
                    const nearby = contains(cx + dx, cz + dz) ? heights[indexOf(cx + dx, cz + dz)] : UNSET_HEIGHT;
                    const distance = Math.abs(nearby * cellHeight - y);
                    if (nearby !== UNSET_HEIGHT && distance < bestDistance) {
                        best = nearby;
                        bestDistance = distance;
                    }
                    // Turn at the corners: up, left, down, then right.
                    if (Math.abs(dx) === ring && Math.abs(dz) === ring) dir = (dir + 3) & 3;
                    dx += DIR_X[dir];
                    dz += DIR_Z[dir];
                }
                if (best !== UNSET_HEIGHT) return best;
            }
            return UNSET_HEIGHT;
        }

        return { fillPatch, heightAt };
    },
);
