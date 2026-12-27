use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use super::search::{NavMeshQuery, Target};
use crate::math::{Vec3, is_finite};

/// The nodes that a path goes through.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct NodePath {
    pub nodes: Vec<NodeRef>,
    /// Whether the path goes all the way to the end. If not, it goes to the node nearest to the end.
    pub complete: bool,
}

impl NavMeshQuery {
    /// Finds a path between two nodes. `None` when a node ref or position isn't valid.
    ///
    /// Shortcuts across polygons are checked with raycasts up to `raycast_distance` long, which makes paths straighter
    /// and the search slower. Use 0 to turn that off.
    pub fn find_node_path<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        end_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> Option<NodePath> {
        let mut path = NodePath::default();
        self.find_node_path_into(&mut path, nav_mesh, start_ref, end_ref, start, end, filter, raycast_distance)
            .then_some(path)
    }

    /// Like [`NavMeshQuery::find_node_path`], writing to a path that can be used again, so that its nodes aren't
    /// allocated for every path. Returns `false` when a node ref or position isn't valid.
    pub fn find_node_path_into<F: QueryFilter>(
        &mut self,
        out: &mut NodePath,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        end_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> bool {
        let complete =
            self.search_nodes_into(&mut out.nodes, nav_mesh, start_ref, end_ref, start, end, filter, raycast_distance);
        out.complete = complete == Some(true);
        complete.is_some()
    }

    /// Finds the nodes of a path, and whether it goes all the way to the end. `None` when a node ref or position isn't
    /// valid.
    #[inline]
    pub(crate) fn search_nodes_into<F: QueryFilter>(
        &mut self,
        nodes: &mut Vec<NodeRef>,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        end_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> Option<bool> {
        nodes.clear();
        let search = &mut self.search;
        search.reset(nav_mesh, true);
        if !nav_mesh.is_valid(start_ref) || !nav_mesh.is_valid(end_ref) || !is_finite(start) || !is_finite(end) {
            return None;
        }
        if start_ref == end_ref {
            nodes.push(start_ref);
            return Some(true);
        }

        let raycast_distance = (raycast_distance > 0.0).then_some(raycast_distance);
        let target = Target { nav_mesh, filter, end_ref, end, raycast_distance };
        search.start(start_ref, start, end);
        while let Some(false) = search.step::<false, F>(&target) {}

        let (best, _) = search.best;
        match raycast_distance {
            None => search.trace_into(best, nodes),
            Some(_) => search.trace_shortcuts_into(best, nav_mesh, filter, nodes),
        }
        Some(nodes.last() == Some(&end_ref))
    }
}
