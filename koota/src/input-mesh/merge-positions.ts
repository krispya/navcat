/** Merges meshes into one, sharing the vertices that have the same position. Leaves out vertices that no triangle uses. */
export function mergePositionsAndIndices(meshes: Iterable<{ positions: ArrayLike<number>; indices: ArrayLike<number> }>): {
    positions: Float32Array;
    indices: Uint32Array;
} {
    const positions: number[] = [];
    const indices: number[] = [];
    const lookup = new Map<string, number>();
    for (const mesh of meshes) {
        for (let i = 0; i < mesh.indices.length; i++) {
            const v = mesh.indices[i] * 3;
            const x = mesh.positions[v];
            const y = mesh.positions[v + 1];
            const z = mesh.positions[v + 2];
            const key = `${x},${y},${z}`;
            let index = lookup.get(key);
            if (index === undefined) {
                index = positions.length / 3;
                lookup.set(key, index);
                positions.push(x, y, z);
            }
            indices.push(index);
        }
    }
    return { positions: Float32Array.from(positions), indices: Uint32Array.from(indices) };
}
