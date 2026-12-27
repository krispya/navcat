//! The graph search shared by the path queries.

use super::filter::QueryFilter;
use super::nav_mesh::{INTERNAL_LINK, NavMesh};
use super::node::NodeRef;
use super::straight_path::PathPoint;
use crate::math::{Vec3, distance};

/// Slightly less than 1, so that the estimate is never more than the real distance because of rounding.
const HEURISTIC_SCALE: f64 = 0.999;

pub(crate) const NO_NODE: u32 = u32::MAX;

pub(crate) const OPEN: u8 = 0x01;
pub(crate) const CLOSED: u8 = 0x02;
/// The parent isn't adjacent, it was found with a raycast.
pub(crate) const PARENT_DETACHED: u8 = 0x04;

/// A node of the nav mesh visited by a search. A polygon can be visited once for each side of the tile it is entered
/// through, and once from inside the tile.
#[derive(Clone, Copy, Debug)]
pub struct SearchNode {
    /// where the node was entered
    pub position: Vec3,
    /// the cost of getting here
    pub cost: f64,
    /// the cost of getting here, plus the estimated cost to the end
    pub total: f64,
    pub node_ref: NodeRef,
    pub(crate) parent: u32,
    pub(crate) state: u8,
    pub(crate) flags: u8,
}

impl SearchNode {
    pub(crate) fn new(node_ref: NodeRef, state: u8, position: Vec3) -> Self {
        Self { position, cost: 0.0, total: 0.0, node_ref, parent: NO_NODE, state, flags: 0 }
    }

    /// The index in [`NavMeshQuery::search_nodes`] of the node this was reached from.
    pub fn parent(&self) -> Option<usize> {
        (self.parent != NO_NODE).then_some(self.parent as usize)
    }

    /// Which side of the tile the polygon was entered through: 0-3, or 0 from inside the tile.
    pub fn side(&self) -> u8 {
        self.state
    }

    /// Whether the node is waiting to be visited.
    pub fn is_open(&self) -> bool {
        self.flags & OPEN != 0
    }

    /// Whether the node was visited.
    pub fn is_closed(&self) -> bool {
        self.flags & CLOSED != 0
    }
}

/// Finds the search node of a node and state, in an array with a slot for every one of them. Fast, but as large as
/// the nav mesh.
#[derive(Clone, Debug)]
pub(crate) struct SlotLookup {
    /// The index of the search node plus `base`. Smaller numbers are from earlier searches.
    slots: Vec<u32>,
    base: u32,
}

impl Default for SlotLookup {
    fn default() -> Self {
        // Above the zeros of slots that weren't used yet.
        Self { slots: Vec::new(), base: 1 }
    }
}

impl SlotLookup {
    #[inline(always)]
    fn slot(node_ref: NodeRef, state: u8) -> usize {
        node_ref.index() * 4 + state as usize
    }

    /// Forgets the last search, which had `used` search nodes.
    #[inline]
    fn reset(&mut self, node_capacity: usize, used: usize) {
        self.base += used as u32;
        if self.base > 1 << 30 {
            self.slots.fill(0);
            self.base = 1;
        }
        self.grow(node_capacity);
    }

    /// Makes space for the nodes of a nav mesh.
    #[inline]
    pub fn grow(&mut self, node_capacity: usize) {
        if self.slots.len() < node_capacity * 4 {
            self.slots.resize(node_capacity * 4, 0);
        }
    }

    /// The index of the search node. When there is none yet, stores and returns `new`.
    #[inline(always)]
    pub fn get_or_insert(&mut self, node_ref: NodeRef, state: u8, new: u32) -> u32 {
        let slot = &mut self.slots[Self::slot(node_ref, state)];
        if *slot < self.base {
            *slot = self.base + new;
        }
        *slot - self.base
    }

    #[inline(always)]
    pub fn set(&mut self, node_ref: NodeRef, state: u8, index: u32) {
        self.slots[Self::slot(node_ref, state)] = self.base + index;
    }

    #[inline(always)]
    pub fn get(&self, node_ref: NodeRef, state: u8) -> Option<u32> {
        let slot = *self.slots.get(Self::slot(node_ref, state))?;
        (slot >= self.base).then(|| slot - self.base)
    }
}

/// The open list is a binary heap that keeps the totals next to each other.
#[derive(Clone, Copy, Debug)]
pub(crate) struct OpenNode {
    pub total: f64,
    pub index: u32,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Search {
    pub lookup: SlotLookup,
    pub nodes: Vec<SearchNode>,
    pub open: Vec<OpenNode>,
    /// the node nearest to the end so far, and its estimated distance
    pub best: (u32, f64),
}

/// What a path search is looking for.
pub(crate) struct Target<'a, F> {
    pub nav_mesh: &'a NavMesh,
    pub filter: &'a F,
    pub end_ref: NodeRef,
    pub end: Vec3,
    /// take shortcuts found with raycasts up to this long
    pub raycast_distance: Option<f64>,
}

impl Search {
    /// Forgets the last search. With `reserve`, this makes space for a search that visits every node from every side,
    /// so that the search itself never has to.
    pub fn reset(&mut self, nav_mesh: &NavMesh, reserve: bool) {
        let node_capacity = nav_mesh.node_capacity();
        self.lookup.reset(node_capacity, self.nodes.len());
        self.nodes.clear();
        self.open.clear();
        if reserve {
            self.nodes.reserve(node_capacity * 4);
            self.open.reserve(node_capacity * 4);
        }
        self.best = (NO_NODE, f64::INFINITY);
    }

    /// Adds a node without checking whether it exists.
    pub fn add(&mut self, node: SearchNode) -> u32 {
        let index = self.nodes.len() as u32;
        self.lookup.get_or_insert(node.node_ref, node.state, index);
        self.nodes.push(node);
        index
    }

    /// Starts a path search from a node.
    pub fn start(&mut self, start_ref: NodeRef, start: Vec3, end: Vec3) {
        let mut node = SearchNode::new(start_ref, 0, start);
        node.total = distance(start, end) * HEURISTIC_SCALE;
        let index = self.add(node);
        self.best = (index, node.total);
        self.push(index);
    }

    /// Puts a node in the open list.
    #[inline]
    pub fn push(&mut self, index: u32) {
        let node = &mut self.nodes[index as usize];
        node.flags |= OPEN;
        let open = OpenNode { total: node.total, index };
        self.open.push(open);
        self.bubble_up(self.open.len() - 1, open);
    }

    /// Moves a node up after its total became less.
    #[inline]
    pub fn update(&mut self, index: u32) {
        let total = self.nodes[index as usize].total;
        if let Some(i) = self.open.iter().position(|open| open.index == index) {
            self.bubble_up(i, OpenNode { total, index });
        }
    }

    /// Takes the node with the lowest total from the open list, and closes it.
    #[inline]
    pub fn pop(&mut self) -> Option<u32> {
        let last = self.open.pop()?;
        let index = match self.open.first() {
            None => last.index,
            Some(first) => {
                let index = first.index;
                self.trickle_down(last);
                index
            }
        };
        let node = &mut self.nodes[index as usize];
        node.flags = (node.flags & !OPEN) | CLOSED;
        Some(index)
    }

    #[inline(always)]
    fn bubble_up(&mut self, mut i: usize, node: OpenNode) {
        let open = &mut self.open[..=i];
        while i > 0 {
            let parent = (i - 1) / 2;
            if open[parent].total <= node.total {
                break;
            }
            open[i] = open[parent];
            i = parent;
        }
        open[i] = node;
    }

    /// Fills the first place of the heap, and puts `node` where it belongs.
    #[inline(always)]
    fn trickle_down(&mut self, node: OpenNode) {
        let open = &mut self.open[..];
        // `node` was the last one, so it most likely belongs near the bottom. Moving the lesser children up all the way
        // takes more moves than stopping at the right place, but it is faster because it is predictable.
        let mut i = 0;
        let mut child = 1;
        while child + 1 < open.len() {
            child += (open[child + 1].total < open[child].total) as usize;
            open[i] = open[child];
            i = child;
            child = i * 2 + 1;
        }
        if child < open.len() {
            open[i] = open[child];
            i = child;
        }
        // Move back up, also past nodes with the same total: that is where going down would have stopped.
        while i > 0 {
            let parent = (i - 1) / 2;
            if open[parent].total < node.total {
                break;
            }
            open[i] = open[parent];
            i = parent;
        }
        open[i] = node;
    }

    /// Takes one step of a path search: closes the best open node and opens its neighbours. Returns whether the end was
    /// reached, or `None` when there is nothing left to search.
    ///
    /// A sliced search has different rules for midpoints and shortcuts. The nav mesh can change while it is going on,
    /// so it skips what it found of nodes that are gone.
    #[inline(always)]
    pub fn step<const SLICED: bool, F: QueryFilter>(&mut self, target: &Target<F>) -> Option<bool> {
        let &Target { nav_mesh, filter, end_ref, end, raycast_distance } = target;
        let best_index = self.pop()?;
        let best = self.nodes[best_index as usize];
        if SLICED && nav_mesh.node(best.node_ref).is_none_or(|node| node.node_ref != best.node_ref) {
            return Some(false);
        }
        if best.node_ref == end_ref {
            self.best.0 = best_index;
            return Some(true);
        }

        let parent = best.parent().map(|i| self.nodes[i]);
        let parent_ref = parent.map(|parent| parent.node_ref);

        // Shortcuts skip the best node, and go from its parent straight to a neighbour.
        let shortcut = match (raycast_distance, parent) {
            (Some(max), Some(parent)) if SLICED || (best.node_ref.is_poly() && parent.node_ref.is_poly()) => {
                Some((max, parent, parent.parent().map(|i| self.nodes[i].node_ref)))
            }
            _ => None,
        };

        let links = nav_mesh.nodes_links(best.node_ref);
        for link in links {
            // Don't go back to where we came from.
            if Some(link.to) == parent_ref || !filter.passes(nav_mesh, link.to) {
                continue;
            }

            let state = if link.side == INTERNAL_LINK { 0 } else { link.side >> 1 };
            let mut index = self.lookup.get_or_insert(link.to, state, self.nodes.len() as u32);
            if SLICED && self.nodes.get(index as usize).is_some_and(|node| node.node_ref != link.to) {
                // The slot is of a node that was removed, and that had the same index.
                index = self.nodes.len() as u32;
                self.lookup.set(link.to, state, index);
            }
            if index as usize == self.nodes.len() {
                let mut position = link.mid_point;
                if SLICED && let Some(first) = links.iter().find(|other| other.to == link.to) {
                    position = first.mid_point;
                }
                self.nodes.push(SearchNode::new(link.to, state, position));
            }
            let neighbour = self.nodes[index as usize];

            let shortcut_cost = shortcut.and_then(|(max, parent, before)| {
                if distance(parent.position, neighbour.position) >= max {
                    return None;
                }
                let mut last = None;
                let hit = nav_mesh.cast_ray::<true, F>(
                    parent.node_ref,
                    parent.position,
                    neighbour.position,
                    filter,
                    before,
                    |node_ref| last = Some(node_ref),
                );
                // The ray can also end on a surface above or below.
                let ends_next_to = last == Some(best.node_ref) || last == Some(link.to);
                (hit.t >= 1.0 && ends_next_to).then_some(parent.cost + hit.cost)
            });
            let mut cost = shortcut_cost.unwrap_or_else(|| {
                let from = best.position;
                best.cost + filter.cost(nav_mesh, from, neighbour.position, parent_ref, best.node_ref, Some(link.to))
            });

            let is_visited = neighbour.flags & (OPEN | CLOSED) != 0;
            let heuristic = if link.to == end_ref {
                cost += filter.cost(nav_mesh, neighbour.position, end, Some(best.node_ref), link.to, None);
                0.0
            } else {
                // The estimate only depends on the position, which stays the same.
                if is_visited && cost >= neighbour.cost {
                    continue;
                }
                distance(neighbour.position, end) * HEURISTIC_SCALE
            };
            let total = cost + heuristic;
            if is_visited && total >= neighbour.total {
                continue;
            }

            let node = &mut self.nodes[index as usize];
            node.cost = cost;
            node.total = total;
            node.flags &= !(CLOSED | PARENT_DETACHED);
            if shortcut_cost.is_some() {
                node.parent = best.parent;
                node.flags |= PARENT_DETACHED;
            } else {
                node.parent = best_index;
            }
            if node.flags & OPEN != 0 {
                self.update(index);
            } else {
                self.push(index);
            }

            if heuristic < self.best.1 {
                self.best = (index, heuristic);
            }
        }
        Some(false)
    }

    /// Replaces the contents of `out` with the nodes from the start to a node.
    #[inline]
    pub fn trace_into(&self, index: u32, out: &mut Vec<NodeRef>) {
        // Counting first is faster than growing the list.
        let mut length = self.ancestors(index).count();
        out.clear();
        out.resize(length, NodeRef::INVALID);
        for node in self.ancestors(index) {
            length -= 1;
            out[length] = node.node_ref;
        }
    }

    /// Like [`Search::trace_into`], filling in the polygons that shortcuts go through.
    pub fn trace_shortcuts_into<F: QueryFilter>(
        &self,
        index: u32,
        nav_mesh: &NavMesh,
        filter: &F,
        out: &mut Vec<NodeRef>,
    ) {
        let mut nodes: Vec<&SearchNode> = self.ancestors(index).collect();
        nodes.reverse();
        out.clear();
        for (i, node) in nodes.iter().enumerate() {
            match nodes.get(i + 1) {
                Some(next) if next.flags & PARENT_DETACHED != 0 => {
                    let visit = |node_ref| out.push(node_ref);
                    nav_mesh.cast_ray::<false, F>(node.node_ref, node.position, next.position, filter, None, visit);
                    // The ray ends on an edge of the next polygon, and can include it already.
                    if out.last() == Some(&next.node_ref) {
                        out.pop();
                    }
                }
                _ => out.push(node.node_ref),
            }
        }
    }

    fn ancestors(&self, index: u32) -> impl Iterator<Item = &SearchNode> {
        std::iter::successors(self.nodes.get(index as usize), |node| self.nodes.get(node.parent as usize))
    }
}

/// Runs path queries. Keep one around: it reuses its memory from one query to the next.
#[derive(Clone, Debug, Default)]
pub struct NavMeshQuery {
    pub(crate) search: Search,
    /// what a smooth path works with: the corners ahead, the polygons of a step, and the nodes that are left
    pub(crate) steer: Vec<PathPoint>,
    pub(crate) visited: Vec<NodeRef>,
    pub(crate) corridor: Vec<NodeRef>,
}

impl NavMeshQuery {
    pub fn new() -> Self {
        Self::default()
    }

    /// The nodes visited by the last query that had to search, for debugging.
    pub fn search_nodes(&self) -> &[SearchNode] {
        &self.search.nodes
    }
}
