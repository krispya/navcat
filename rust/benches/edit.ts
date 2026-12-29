import type { Box3 } from 'math/shapes';
import type { Scene } from '../tests/parity/scenes';

/** Raise the second box by 0.9 m. Its footprint straddles a tile boundary. See bench_edits in compare.rs. */
export function raiseBox({ positions, indices }: Scene) {
    const raised = positions.slice();
    const changed: Box3 = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    // The floor and one other box precede this one. Each box has eight vertices.
    for (let i = 48; i < 72; i += 3) {
        raised[i + 1] += 0.9;
        for (let axis = 0; axis < 3; axis++) {
            changed[axis] = Math.min(changed[axis], positions[i + axis]);
            changed[axis + 3] = Math.max(changed[axis + 3], raised[i + axis]);
        }
    }
    return { raised: { positions: raised, indices }, changed };
}
