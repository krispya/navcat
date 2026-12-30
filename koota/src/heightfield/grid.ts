import type { Box3 } from 'math/shapes';

/** The ceiling of a span with nothing above it. */
export const MAX_HEIGHT = 0xffff;

/** The highest top of a span. */
export const SPAN_MAX_HEIGHT = 0x1fff;

/** How many cells along x and z cover `bounds`. */
export function calculateGridSize(bounds: Box3, cellSize: number): [width: number, height: number] {
    return [Math.floor((bounds[3] - bounds[0]) / cellSize + 0.5), Math.floor((bounds[5] - bounds[2]) / cellSize + 0.5)];
}
