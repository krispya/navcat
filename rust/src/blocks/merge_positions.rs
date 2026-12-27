use crate::hash::IntMap;

/// Merges meshes into one, sharing the vertices that have the same position. Vertices that no triangle uses are left out.
pub fn merge_positions_and_indices<'a>(
    meshes: impl IntoIterator<Item = (&'a [f32], &'a [u32])>,
) -> (Vec<f32>, Vec<u32>) {
    let mut merged_positions = Vec::new();
    let mut merged_indices = Vec::new();
    let mut lookup: IntMap<[u32; 3], u32> = IntMap::default();
    for (positions, indices) in meshes {
        for &index in indices {
            let i = index as usize * 3;
            let position = [positions[i], positions[i + 1], positions[i + 2]];
            // Adding zero turns -0 into 0, so that they count as the same.
            let key = position.map(|v| (v + 0.0).to_bits());
            let next = merged_positions.len() as u32 / 3;
            let merged = *lookup.entry(key).or_insert(next);
            if merged == next {
                merged_positions.extend(position);
            }
            merged_indices.push(merged);
        }
    }
    (merged_positions, merged_indices)
}
