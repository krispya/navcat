import { createActions } from 'koota';
import { reserveSort } from '../sorting/sort';
import { countChunks, RECT, subdivide } from './chunks';
import { NULL_AREA } from './config';
import { Chunks, ChunkTriangles, InputTriangles } from './traits';
import { markWalkableTriangles } from './triangles';

/** What to do with the triangles of a scene. */
export const inputMeshActions = createActions((world) => ({
    /** Finds out which of the first `count` triangles can be walked on. Returns the areas of all of them. */
    markTriangles(
        positions: ArrayLike<number>,
        indices: ArrayLike<number>,
        count: number,
        walkableSlopeAngle: number,
    ): Uint8Array {
        const triangles = world.get(InputTriangles)!;
        triangles.resize(count);
        const areas = triangles.columns.area.subarray(0, count);
        areas.fill(NULL_AREA);
        markWalkableTriangles(positions, indices, areas, walkableSlopeAngle);
        return areas;
    },

    /**
     * Sorts triangles into chunks of up to `trianglesPerChunk`. Afterwards `ChunkTriangles.corners` has three vertices per triangle,
     * one chunk after another.
     */
    buildChunks(positions: ArrayLike<number>, indices: ArrayLike<number>, trianglesPerChunk = 256) {
        const count = Math.floor(indices.length / 3);
        const triangles = world.get(ChunkTriangles)!;
        triangles.resize(count);
        world.get(Chunks)!.resize(count > 0 ? countChunks(count, trianglesPerChunk) : 0);
        const scratch = reserveSort(world, count);
        const { corners, bounds: rects, order } = triangles.columns;
        for (let t = 0; t < count; t++) {
            const a = indices[t * 3] * 3;
            const b = indices[t * 3 + 1] * 3;
            const c = indices[t * 3 + 2] * 3;
            rects[t * RECT] = Math.min(positions[a], positions[b], positions[c]);
            rects[t * RECT + 1] = Math.min(positions[a + 2], positions[b + 2], positions[c + 2]);
            rects[t * RECT + 2] = Math.max(positions[a], positions[b], positions[c]);
            rects[t * RECT + 3] = Math.max(positions[a + 2], positions[b + 2], positions[c + 2]);
            order[t] = t;
        }
        if (count > 0) subdivide(world, scratch, 0, 0, count, trianglesPerChunk);
        for (let i = 0; i < count; i++) {
            for (let corner = 0; corner < 3; corner++) corners[i * 3 + corner] = indices[order[i] * 3 + corner];
        }
    },
}));
