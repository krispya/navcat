use crate::math::Box3;

/// The largest number in the bounds.
pub(crate) const BV_LIMIT: u32 = 0x7fff;
/// The bit above each number. With this set in `a`, `a - b` compares both numbers at once: the bit stays set when the
/// number in `a` isn't less than the one in `b`.
pub(crate) const GUARD: u32 = 0x8000_8000;

/// Two numbers of 15 bits in one integer, with a bit above each of them.
#[inline(always)]
pub(crate) fn pack(low: u32, high: u32) -> u32 {
    low | (high << 16)
}

/// Bounds are whole numbers of 15 bits relative to the tile, rounded inwards. Queries round their box to whole
/// numbers, so rounding the bounds doesn't change what overlaps.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BvNode {
    /// the minimum x and z
    pub min: u32,
    /// the maximum x and z, with the guard bits set
    pub max: u32,
    /// the minimum y, and how far the maximum y is below the limit
    pub y: u32,
    /// For a leaf the node of its polygon, or the polygon itself while the tile isn't part of a nav mesh. Otherwise
    /// the negated number of nodes to skip past everything below this one.
    pub index: i32,
}

/// A box to look for, in the units of a tree.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BvBox {
    /// the minimum x and z
    pub min: u32,
    /// the maximum x and z, with the guard bits set
    pub max: u32,
    /// the maximum y and how far the minimum y is below the limit, with the guard bits set
    pub y: u32,
}

impl BvNode {
    /// A node around bounds in the units of the tree.
    #[inline(always)]
    fn new(bounds: &Box3, index: i32) -> Self {
        Self {
            min: pack(limit(bounds[0].ceil()), limit(bounds[2].ceil())),
            max: pack(limit(bounds[3].floor()), limit(bounds[5].floor())) | GUARD,
            y: pack(limit(bounds[1].ceil()), BV_LIMIT - limit(bounds[4].floor())),
            index,
        }
    }

    #[inline(always)]
    pub fn overlaps(&self, query: &BvBox) -> bool {
        let comparison =
            self.max.wrapping_sub(query.min) & query.max.wrapping_sub(self.min) & query.y.wrapping_sub(self.y);
        comparison & GUARD == GUARD
    }
}

/// A bounding volume tree over the polygons of a tile, in traversal order.
#[derive(Clone, Debug, Default)]
pub(crate) struct BvTree {
    pub nodes: Vec<BvNode>,
    /// the polygon of every leaf, and 0 for the other nodes
    polys: Vec<u32>,
    /// the units of the bounds per world unit
    pub quant_factor: f64,
}

/// What building a tree works with.
struct Builder<'a> {
    /// the bounds of every polygon
    boxes: &'a [Box3],
    nodes: Vec<BvNode>,
    /// The polygons that are being sorted, each with the number it is sorted by. Comparing numbers that are next to
    /// each other is faster than looking up the number of every polygon.
    keyed: Vec<(f64, u32)>,
}

impl BvTree {
    /// Builds the tree from the bounds of every polygon, in the units of the tree.
    pub fn new(poly_bounds: impl Iterator<Item = Box3>, quant_factor: f64) -> Self {
        let boxes: Vec<Box3> = poly_bounds.collect();
        let mut order: Vec<u32> = (0..boxes.len() as u32).collect();
        let nodes = Vec::with_capacity((boxes.len() * 2).saturating_sub(1));
        let mut builder = Builder { boxes: &boxes, nodes, keyed: Vec::with_capacity(boxes.len()) };
        match &mut order[..] {
            [] => {}
            &mut [leaf] => builder.leaf(leaf),
            order => builder.subdivide(order),
        }
        let nodes = builder.nodes;
        let polys = nodes.iter().map(|node| node.index.max(0) as u32).collect();
        Self { nodes, polys, quant_factor }
    }

    /// Points the leaves to the nodes of their polygons, when the tile is added to a nav mesh.
    pub fn set_nodes(&mut self, poly_nodes: &[u32]) {
        for (node, &poly) in self.nodes.iter_mut().zip(&self.polys) {
            if node.index >= 0 {
                node.index = poly_nodes[poly as usize] as i32;
            }
        }
    }
}

fn limit(value: f64) -> u32 {
    value.clamp(0.0, BV_LIMIT as f64) as u32
}

impl Builder<'_> {
    #[inline(always)]
    fn leaf(&mut self, poly: u32) {
        self.nodes.push(BvNode::new(&self.boxes[poly as usize], poly as i32));
    }

    /// Adds the nodes for at least two polygons.
    fn subdivide(&mut self, order: &mut [u32]) {
        let boxes = self.boxes;
        let mut bounds = boxes[order[0] as usize];
        for &poly in &order[1..] {
            let other = &boxes[poly as usize];
            for axis in 0..3 {
                bounds[axis] = bounds[axis].min(other[axis]);
                bounds[axis + 3] = bounds[axis + 3].max(other[axis + 3]);
            }
        }
        let node = self.nodes.len();
        self.nodes.push(BvNode::new(&bounds, -3));

        // Split in half along the longest axis.
        let size = [bounds[3] - bounds[0], bounds[4] - bounds[1], bounds[5] - bounds[2]];
        let mut axis = if size[1] > size[0] { 1 } else { 0 };
        if size[2] > size[axis] {
            axis = 2;
        }
        // Two thirds of the nodes are a leaf or right above two of them. Those don't need a call each, or a sort.
        if let &mut [first, second] = order {
            let is_swapped = boxes[second as usize][axis] < boxes[first as usize][axis];
            self.leaf(if is_swapped { second } else { first });
            self.leaf(if is_swapped { first } else { second });
            return;
        }
        // Polygons with the same number stay in order.
        self.keyed.clear();
        self.keyed.extend(order.iter().map(|&poly| (boxes[poly as usize][axis], poly)));
        if !self.keyed.is_sorted_by(|a, b| a.0 <= b.0) {
            self.keyed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            for (poly, keyed) in order.iter_mut().zip(&self.keyed) {
                *poly = keyed.1;
            }
        }

        let (left, right) = order.split_at_mut(order.len() / 2);
        match left {
            &mut [leaf] => self.leaf(leaf),
            _ => self.subdivide(left),
        }
        // The second half has at least two polygons.
        self.subdivide(right);

        self.nodes[node].index = -((self.nodes.len() - node) as i32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The plain way to build the tree: a call for every node, and a sort of the boxes themselves.
    fn reference(items: &mut [(Box3, u32)], nodes: &mut Vec<BvNode>) {
        let mut bounds = items[0].0;
        for (other, _) in &items[1..] {
            for axis in 0..3 {
                bounds[axis] = bounds[axis].min(other[axis]);
                bounds[axis + 3] = bounds[axis + 3].max(other[axis + 3]);
            }
        }
        let node = nodes.len();
        nodes.push(BvNode::new(&bounds, items[0].1 as i32));
        if items.len() == 1 {
            return;
        }
        let size = [bounds[3] - bounds[0], bounds[4] - bounds[1], bounds[5] - bounds[2]];
        let mut axis = if size[1] > size[0] { 1 } else { 0 };
        if size[2] > size[axis] {
            axis = 2;
        }
        items.sort_by(|a, b| a.0[axis].partial_cmp(&b.0[axis]).unwrap_or(std::cmp::Ordering::Equal));
        let (left, right) = items.split_at_mut(items.len() / 2);
        reference(left, nodes);
        reference(right, nodes);
        nodes[node].index = -((nodes.len() - node) as i32);
    }

    #[test]
    fn builds_the_same_tree_as_sorting_the_boxes() {
        let mut seed = 12345_u32;
        let mut random = |range: u32| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            ((seed >> 8) % range) as f64
        };
        for count in (0..40).chain([100, 257, 1000]) {
            // Few different numbers, so that many boxes start at the same one.
            for range in [3, 20, 1000] {
                let boxes: Vec<Box3> = (0..count)
                    .map(|_| {
                        let min = [random(range), random(range), random(range)];
                        let half = if range == 1000 { 0.5 } else { 1.0 };
                        [min[0], min[1], min[2], min[0] + random(4) * half, min[1] + random(4), min[2] + random(4)]
                    })
                    .collect();
                let mut items: Vec<(Box3, u32)> = boxes.iter().copied().zip(0..).collect();
                let mut expected = Vec::new();
                if !items.is_empty() {
                    reference(&mut items, &mut expected);
                }
                let tree = BvTree::new(boxes.into_iter(), 1.0);
                let fields = |node: &BvNode| (node.min, node.max, node.y, node.index);
                assert_eq!(
                    tree.nodes.iter().map(fields).collect::<Vec<_>>(),
                    expected.iter().map(fields).collect::<Vec<_>>(),
                    "{count} boxes in {range}"
                );
            }
        }
    }
}
