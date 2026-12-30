import type { Box3 } from 'math/shapes';

/** How many cells along x and z cover `bounds`. */
export function calculateGridSize(bounds: Box3, cellSize: number): [width: number, height: number] {
    return [Math.floor((bounds[3] - bounds[0]) / cellSize + 0.5), Math.floor((bounds[5] - bounds[2]) / cellSize + 0.5)];
}
