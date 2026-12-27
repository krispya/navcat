use std::cmp::Ordering;
use std::ops::Range;

use crate::math::vertex;

/// A node of a [`ChunkyTriMesh`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chunk {
    /// bounds on the xz plane
    pub min: [f64; 2],
    pub max: [f64; 2],
    /// where the triangles of the chunk start in `ChunkyTriMesh::triangles`
    first: u32,
    /// the number of triangles, or 0 for a node with children
    count: u32,
    /// the number of nodes to skip to get past everything below this one
    escape: u32,
}

/// Triangles sorted into chunks that are near each other on the xz plane, for finding the triangles in a tile.
#[derive(Clone, Debug, Default)]
pub struct ChunkyTriMesh {
    nodes: Vec<Chunk>,
    triangles: Vec<[u32; 3]>,
}

struct Item {
    min: [f64; 2],
    max: [f64; 2],
    triangle: [u32; 3],
}

impl ChunkyTriMesh {
    /// Sorts triangles into chunks of up to `triangles_per_chunk`. 256 works well.
    pub fn new<T: Copy + Into<f64>>(positions: &[T], indices: &[u32], triangles_per_chunk: usize) -> Self {
        let mut items: Vec<Item> = indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|tri| {
                let [a, b, c] = [0, 1, 2].map(|i| vertex(positions, tri[i] as usize));
                Item {
                    min: [a[0].min(b[0]).min(c[0]), a[2].min(b[2]).min(c[2])],
                    max: [a[0].max(b[0]).max(c[0]), a[2].max(b[2]).max(c[2])],
                    triangle: [tri[0], tri[1], tri[2]],
                }
            })
            .collect();
        let mut mesh = Self { nodes: Vec::new(), triangles: Vec::with_capacity(items.len()) };
        if !items.is_empty() {
            mesh.subdivide(&mut items, triangles_per_chunk.max(1));
        }
        mesh
    }

    fn subdivide(&mut self, items: &mut [Item], triangles_per_chunk: usize) {
        let (mut min, mut max) = (items[0].min, items[0].max);
        for item in &items[1..] {
            for axis in 0..2 {
                min[axis] = min[axis].min(item.min[axis]);
                max[axis] = max[axis].max(item.max[axis]);
            }
        }

        let node = self.nodes.len();
        self.nodes.push(Chunk { min, max, first: self.triangles.len() as u32, count: 0, escape: 1 });
        if items.len() <= triangles_per_chunk {
            self.nodes[node].count = items.len() as u32;
            self.triangles.extend(items.iter().map(|item| item.triangle));
            return;
        }

        // The order of equal items has an effect on the result, so the sort has to be stable.
        let axis = (max[1] - min[1] > max[0] - min[0]) as usize;
        items.sort_by(|a, b| a.min[axis].partial_cmp(&b.min[axis]).unwrap_or(Ordering::Equal));
        let (left, right) = items.split_at_mut(items.len() / 2);
        self.subdivide(left, triangles_per_chunk);
        self.subdivide(right, triangles_per_chunk);
        self.nodes[node].escape = (self.nodes.len() - node) as u32;
    }

    /// All triangles, in the order of their chunks.
    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }

    /// The triangles of the chunks that touch a rectangle on the xz plane, one chunk at a time.
    pub fn chunks_in_rect(&self, min: [f64; 2], max: [f64; 2]) -> impl Iterator<Item = &[[u32; 3]]> {
        self.chunk_ranges_in_rect(min, max).map(|range| &self.triangles[range])
    }

    /// Like [`chunks_in_rect`](Self::chunks_in_rect), but where the triangles are in [`triangles`](Self::triangles),
    /// for what is known about every triangle.
    pub fn chunk_ranges_in_rect(&self, min: [f64; 2], max: [f64; 2]) -> impl Iterator<Item = Range<usize>> {
        self.chunks(move |node| {
            min[0] <= node.max[0] && max[0] >= node.min[0] && min[1] <= node.max[1] && max[1] >= node.min[1]
        })
    }

    /// The triangles of the chunks that a line segment on the xz plane goes through, one chunk at a time.
    pub fn chunks_on_segment(&self, p: [f64; 2], q: [f64; 2]) -> impl Iterator<Item = &[[u32; 3]]> {
        self.chunks(move |node| overlaps_segment(p, q, node.min, node.max)).map(|range| &self.triangles[range])
    }

    fn chunks(&self, overlaps: impl Fn(&Chunk) -> bool) -> impl Iterator<Item = Range<usize>> {
        let mut index = 0;
        std::iter::from_fn(move || {
            while let Some(node) = self.nodes.get(index) {
                if !overlaps(node) {
                    index += node.escape as usize;
                    continue;
                }
                index += 1;
                if node.count > 0 {
                    return Some(node.first as usize..(node.first + node.count) as usize);
                }
            }
            None
        })
    }
}

fn overlaps_segment(p: [f64; 2], q: [f64; 2], min: [f64; 2], max: [f64; 2]) -> bool {
    let (mut t_min, mut t_max) = (0.0f64, 1.0f64);
    for axis in 0..2 {
        let d = q[axis] - p[axis];
        if d.abs() < 1e-6 {
            // Parallel to the sides.
            if p[axis] < min[axis] || p[axis] > max[axis] {
                return false;
            }
            continue;
        }
        let a = (min[axis] - p[axis]) * (1.0 / d);
        let b = (max[axis] - p[axis]) * (1.0 / d);
        t_min = t_min.max(a.min(b));
        t_max = t_max.min(a.max(b));
        if t_min > t_max {
            return false;
        }
    }
    true
}
