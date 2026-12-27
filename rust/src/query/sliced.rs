use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use super::node_path::NodePath;
use super::search::{NO_NODE, Search, Target};
use crate::math::{Vec3, is_finite};

const ANY_ANGLE_RAYCAST_DISTANCE: f64 = 5.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SlicedStatus {
    #[default]
    NotStarted,
    InProgress,
    /// the end was reached
    Complete,
    /// the end can't be reached
    Partial,
    /// the nav mesh changed, and the start or the end no longer exists
    Failed,
}

/// A path search that can be spread out over time, without the filter that says where it can go. The crowd keeps a few
/// of these for all of its agents, which each have a filter of their own.
#[derive(Clone, Debug)]
pub(crate) struct SlicedSearch {
    search: Search,
    status: SlicedStatus,
    start_ref: NodeRef,
    end_ref: NodeRef,
    end: Vec3,
    any_angle: bool,
}

impl Default for SlicedSearch {
    fn default() -> Self {
        Self {
            search: Search::default(),
            status: SlicedStatus::NotStarted,
            start_ref: NodeRef::INVALID,
            end_ref: NodeRef::INVALID,
            end: [0.0; 3],
            any_angle: false,
        }
    }
}

impl SlicedSearch {
    pub fn status(&self) -> SlicedStatus {
        self.status
    }

    pub fn start(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        end_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        any_angle: bool,
    ) -> SlicedStatus {
        self.search.reset(nav_mesh, true);
        self.start_ref = start_ref;
        self.end_ref = end_ref;
        self.end = end;
        self.any_angle = any_angle;
        self.status =
            if !nav_mesh.is_valid(start_ref) || !nav_mesh.is_valid(end_ref) || !is_finite(start) || !is_finite(end) {
                SlicedStatus::Failed
            } else {
                self.search.start(start_ref, start, end);
                if start_ref == end_ref { SlicedStatus::Complete } else { SlicedStatus::InProgress }
            };
        self.status
    }

    pub fn update<F: QueryFilter>(&mut self, nav_mesh: &NavMesh, filter: &F, max_iterations: usize) -> usize {
        if self.status != SlicedStatus::InProgress {
            return 0;
        }
        if !nav_mesh.is_valid(self.start_ref) || !nav_mesh.is_valid(self.end_ref) {
            self.status = SlicedStatus::Failed;
            return 0;
        }

        // Tiles can have been added since the start.
        self.search.lookup.grow(nav_mesh.node_capacity());
        let raycast_distance = self.any_angle.then_some(ANY_ANGLE_RAYCAST_DISTANCE);
        let target = Target { nav_mesh, filter, end_ref: self.end_ref, end: self.end, raycast_distance };
        let search = &mut self.search;
        let mut iterations = 0;
        while iterations < max_iterations {
            match search.step::<true, F>(&target) {
                Some(false) => iterations += 1,
                Some(true) => {
                    self.status = SlicedStatus::Complete;
                    return iterations + 1;
                }
                None => break,
            }
        }
        if search.open.is_empty() {
            self.status = SlicedStatus::Partial;
        }
        iterations
    }

    pub fn finish_into<F: QueryFilter>(&mut self, out: &mut NodePath, nav_mesh: &NavMesh, filter: &F) -> bool {
        let (best, _) = self.search.best;
        self.finish_at(out, nav_mesh, filter, best)
    }

    pub fn finish_partial_into<F: QueryFilter>(
        &mut self,
        out: &mut NodePath,
        nav_mesh: &NavMesh,
        filter: &F,
        existing_path: &[NodeRef],
    ) -> bool {
        let visited = |node_ref: &NodeRef| self.search.nodes.iter().position(|node| node.node_ref == *node_ref);
        let furthest = existing_path.iter().rev().find_map(visited).map_or(self.search.best.0, |i| i as u32);
        self.finish_at(out, nav_mesh, filter, furthest)
    }

    fn finish_at<F: QueryFilter>(&mut self, out: &mut NodePath, nav_mesh: &NavMesh, filter: &F, index: u32) -> bool {
        let failed = self.status == SlicedStatus::Failed || index == NO_NODE;
        self.status = SlicedStatus::NotStarted;
        out.nodes.clear();
        out.complete = false;
        if failed {
            return false;
        }
        if self.any_angle {
            self.search.trace_shortcuts_into(index, nav_mesh, filter, &mut out.nodes);
        } else {
            self.search.trace_into(index, &mut out.nodes);
        }
        out.complete = out.nodes.last() == Some(&self.end_ref);
        true
    }
}

/// A path search that can be spread out over time.
///
/// Call [`start`](Self::start), then [`update`](Self::update) while the status is [`SlicedStatus::InProgress`], and
/// [`finish`](Self::finish).
///
/// A search makes space for visiting every node of the nav mesh, so that it never has to while it is going on. Use
/// one for many searches, instead of making a new one for each.
#[derive(Clone, Debug)]
pub struct SlicedNodePathQuery<F> {
    search: SlicedSearch,
    filter: F,
}

impl<F: QueryFilter> SlicedNodePathQuery<F> {
    pub fn new(filter: F) -> Self {
        Self { search: SlicedSearch::default(), filter }
    }

    pub fn filter(&self) -> &F {
        &self.filter
    }

    pub fn status(&self) -> SlicedStatus {
        self.search.status()
    }

    /// Starts a new search. With `any_angle`, the search takes shortcuts found with raycasts, for straighter paths.
    pub fn start(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        end_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        any_angle: bool,
    ) -> SlicedStatus {
        self.search.start(nav_mesh, start_ref, end_ref, start, end, any_angle)
    }

    /// Visits up to `max_iterations` nodes. Returns how many were visited.
    pub fn update(&mut self, nav_mesh: &NavMesh, max_iterations: usize) -> usize {
        self.search.update(nav_mesh, &self.filter, max_iterations)
    }

    /// The path to the end, or to the node nearest to the end that was visited. `None` when the search failed.
    pub fn finish(&mut self, nav_mesh: &NavMesh) -> Option<NodePath> {
        let mut path = NodePath::default();
        self.finish_into(&mut path, nav_mesh).then_some(path)
    }

    /// Like [`finish`](Self::finish), writing to a path that can be used again. Returns `false` when the search
    /// failed.
    pub fn finish_into(&mut self, out: &mut NodePath, nav_mesh: &NavMesh) -> bool {
        self.search.finish_into(out, nav_mesh, &self.filter)
    }

    /// The path to the node furthest along `existing_path` that was visited, for searches that are cut short.
    /// Without one, this is the same as [`finish`](Self::finish).
    pub fn finish_partial(&mut self, nav_mesh: &NavMesh, existing_path: &[NodeRef]) -> Option<NodePath> {
        let mut path = NodePath::default();
        self.finish_partial_into(&mut path, nav_mesh, existing_path).then_some(path)
    }

    /// Like [`finish_partial`](Self::finish_partial), writing to a path that can be used again. Returns `false` when
    /// the search failed.
    pub fn finish_partial_into(&mut self, out: &mut NodePath, nav_mesh: &NavMesh, existing_path: &[NodeRef]) -> bool {
        self.search.finish_partial_into(out, nav_mesh, &self.filter, existing_path)
    }
}
