// Scenes and random numbers shared by the parity test and the benchmarks. The Rust versions are in ../common/mod.rs.

import { readFileSync } from 'node:fs';
import type { Vec3 } from 'math';

/** mulberry32 */
export const createRandom = (seed: number) => {
    // V8 is three times slower with the state in a variable that the function captures.
    const state = new Int32Array([seed]);
    return () => {
        const s = (state[0] + 0x6d2b79f5) | 0;
        state[0] = s;
        let t = Math.imul(s ^ (s >>> 15), s | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
};

export type Scene = { positions: Float32Array; indices: Uint32Array };

export const loadNavTest = (): Scene => {
    // The comment keeps Vite from turning the file into an asset.
    const url = new URL(/* @vite-ignore */ '../../../bench/fixtures/nav-test.json', import.meta.url);
    const fixture = JSON.parse(readFileSync(url, 'utf8'));
    return { positions: new Float32Array(fixture.positions), indices: new Uint32Array(fixture.indices) };
};

/** A floor of 2 `size` with randomly placed, tilted boxes. Rotations avoid sin and cos, which may differ between languages. */
export const createBoxes = (seed: number, count: number, size = 10): Scene => {
    const rand = createRandom(seed);
    const positions: number[] = [];
    const indices: number[] = [];
    const rotation = (t: number) => [(1 - t * t) / (1 + t * t), (2 * t) / (1 + t * t)];
    const addBox = (center: Vec3, half: Vec3, yaw: number, pitch: number) => {
        const [cy, sy] = rotation(yaw);
        const [cp, sp] = rotation(pitch);
        const base = positions.length / 3;
        for (let i = 0; i < 8; i++) {
            const x = i & 1 ? half[0] : -half[0];
            const y = i & 2 ? half[1] : -half[1];
            const z = i & 4 ? half[2] : -half[2];
            const px = cp * x - sp * y;
            const py = sp * x + cp * y;
            positions.push(center[0] + cy * px + sy * z, center[1] + py, center[2] - sy * px + cy * z);
        }
        for (const [a, b, c, d] of [
            [2, 6, 7, 3],
            [0, 1, 5, 4],
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ]) {
            indices.push(base + a, base + b, base + c, base + a, base + c, base + d);
        }
    };
    addBox([0, -0.5, 0], [size, 0.5, size], 0, 0);
    for (let i = 0; i < count; i++) {
        const center: Vec3 = [rand() * 2 * size - size, rand() * 3, rand() * 2 * size - size];
        const half: Vec3 = [0.3 + rand() * 2.5, 0.1 + rand() * 0.6, 0.3 + rand() * 2.5];
        const yaw = rand();
        addBox(center, half, yaw, rand() < 0.5 ? 0 : rand() * 0.3 - 0.15);
    }
    return { positions: new Float32Array(positions), indices: new Uint32Array(indices) };
};
