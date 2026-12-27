use crate::math::{Vec3, distance, scale_and_add, sub};
use crate::query::{
    NavMesh, NavMeshQuery, NodePath, NodeRef, PathPoint, QueryFilter, RaycastResult, SlicedSearch, StraightPathOptions,
    SurfaceMove, merge_corridor_start_moved,
};

/// Corners closer than this are skipped.
const MIN_CORNER_DISTANCE: f64 = 0.01;

/// The polygons between an agent and its target.
///
/// The corridor follows the agent when that doesn't move exactly along its path, so it rarely has to be searched again.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PathCorridor {
    position: Vec3,
    target: Vec3,
    path: Vec<NodeRef>,
}

/// The other side of an off-mesh connection, see [`PathCorridor::move_over_off_mesh_connection`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OffMeshCrossing {
    pub start: Vec3,
    pub end: Vec3,
    /// the polygon the connection leads to
    pub end_ref: NodeRef,
}

impl PathCorridor {
    /// A corridor of a single polygon.
    pub fn new(node_ref: NodeRef, position: Vec3) -> Self {
        Self { position, target: position, path: vec![node_ref] }
    }

    pub fn position(&self) -> Vec3 {
        self.position
    }

    pub fn target(&self) -> Vec3 {
        self.target
    }

    /// The nodes from the position to the target.
    pub fn path(&self) -> &[NodeRef] {
        &self.path
    }

    /// The polygon the position is in.
    pub fn first(&self) -> NodeRef {
        self.path.first().copied().unwrap_or(NodeRef::INVALID)
    }

    /// The polygon the target is in.
    pub fn last(&self) -> NodeRef {
        self.path.last().copied().unwrap_or(NodeRef::INVALID)
    }

    /// Goes back to a single polygon.
    pub fn reset(&mut self, node_ref: NodeRef, position: Vec3) {
        self.position = position;
        self.target = position;
        self.path.clear();
        self.path.push(node_ref);
    }

    /// Sets a new target. The path has to start in the polygon the position is in.
    pub fn set_path(&mut self, target: Vec3, path: Vec<NodeRef>) {
        self.target = target;
        self.path = path;
    }

    /// Like [`set_path`](Self::set_path), copying the path to the memory of the one before.
    pub fn copy_path(&mut self, target: Vec3, path: &[NodeRef]) {
        self.target = target;
        self.path.clear();
        self.path.extend_from_slice(path);
    }

    /// Moves along the surface towards a new position. Returns whether the corridor is still on the nav mesh.
    pub fn move_position<F: QueryFilter>(
        &mut self,
        query: &mut NavMeshQuery,
        nav_mesh: &NavMesh,
        position: Vec3,
        filter: &F,
    ) -> bool {
        self.move_position_with(query, &mut SurfaceMove::new(), nav_mesh, position, filter)
    }

    /// Like [`move_position`](Self::move_position), with a result to work with that can be used again, so that its
    /// list of polygons isn't allocated for every move.
    pub fn move_position_with<F: QueryFilter>(
        &mut self,
        query: &mut NavMeshQuery,
        moved: &mut SurfaceMove,
        nav_mesh: &NavMesh,
        position: Vec3,
        filter: &F,
    ) -> bool {
        if !query.move_along_surface_into(moved, nav_mesh, self.first(), self.position, position, filter) {
            return false;
        }
        merge_corridor_start_moved(&mut self.path, &moved.visited, usize::MAX);
        self.position = moved.position;
        true
    }

    /// The next corners on the way to the target, up to the next off-mesh connection. `None` when the path is broken.
    pub fn find_corners(&self, nav_mesh: &NavMesh, max_corners: usize) -> Option<Vec<PathPoint>> {
        let mut corners = Vec::with_capacity(8);
        self.find_corners_into(&mut corners, nav_mesh, max_corners).then_some(corners)
    }

    /// Like [`find_corners`](Self::find_corners), replacing the contents of `corners`. Returns `false` when the path
    /// is broken, and leaves no corners then.
    pub fn find_corners_into(&self, corners: &mut Vec<PathPoint>, nav_mesh: &NavMesh, max_corners: usize) -> bool {
        let options = StraightPathOptions { max_points: Some(max_corners), ..StraightPathOptions::default() };
        let found = nav_mesh.straight_points_into(corners, self.position, self.target, &self.path, options);
        if found.is_none() || corners.is_empty() {
            corners.clear();
            return false;
        }
        let is_ahead = |corner: &PathPoint| {
            corner.is_off_mesh_start() || distance(self.position, corner.position) > MIN_CORNER_DISTANCE
        };
        corners.drain(..corners.iter().position(is_ahead).unwrap_or(corners.len()));
        if let Some(connection) = corners.iter().position(PathPoint::is_off_mesh_start) {
            corners.truncate(connection + 1);
        }
        true
    }

    /// Whether the next `max_look_ahead` nodes still exist and pass the filter.
    pub fn is_valid<F: QueryFilter>(&self, nav_mesh: &NavMesh, max_look_ahead: usize, filter: &F) -> bool {
        let ahead = &self.path[..self.path.len().min(max_look_ahead)];
        ahead.iter().all(|&node_ref| nav_mesh.is_valid(node_ref) && filter.passes(nav_mesh, node_ref))
    }

    /// Moves the start to a polygon that isn't connected to the rest of the path, after the old one disappeared.
    pub fn fix_start(&mut self, node_ref: NodeRef, position: Vec3) {
        self.position = position;
        if self.path.len() < 3 {
            let last = self.path.last().copied();
            self.path.clear();
            self.path.extend([node_ref, NodeRef::INVALID]);
            self.path.extend(last);
        } else {
            self.path[0] = node_ref;
            self.path[1] = NodeRef::INVALID;
        }
    }

    /// Continues on the other side of an off-mesh connection on the path.
    pub fn move_over_off_mesh_connection(
        &mut self,
        nav_mesh: &NavMesh,
        connection: NodeRef,
    ) -> Option<OffMeshCrossing> {
        let index = self.path.iter().position(|&node_ref| node_ref == connection)?;
        let before = *self.path.get(index.checked_sub(1)?)?;
        self.path.drain(..=index);
        let (start, end, end_ref) = nav_mesh.off_mesh_crossing(before, connection)?;
        self.position = end;
        Some(OffMeshCrossing { start, end, end_ref })
    }

    /// Looks for a shorter path nearby. Agents that are pushed off their path can end up with a detour.
    pub fn optimize_topology<F: QueryFilter>(&mut self, nav_mesh: &NavMesh, filter: &F) -> bool {
        self.optimize_topology_with(&mut SlicedSearch::default(), &mut NodePath::default(), nav_mesh, filter)
    }

    /// [`optimize_topology`](Self::optimize_topology) with a search and a path to work with that can be used again.
    pub(crate) fn optimize_topology_with<F: QueryFilter>(
        &mut self,
        search: &mut SlicedSearch,
        found: &mut NodePath,
        nav_mesh: &NavMesh,
        filter: &F,
    ) -> bool {
        const MAX_ITERATIONS: usize = 32;
        if self.path.len() < 3 {
            return false;
        }
        search.start(nav_mesh, self.first(), self.last(), self.position, self.target, false);
        search.update(nav_mesh, filter, MAX_ITERATIONS);
        if !search.finish_partial_into(found, nav_mesh, filter, &self.path) {
            return false;
        }
        self.merge_shortcut(&found.nodes);
        true
    }

    /// Takes a shortcut when a point further along the path can be seen from the position. `range` is how far to look.
    pub fn optimize_visibility<F: QueryFilter>(&mut self, nav_mesh: &NavMesh, next: Vec3, range: f64, filter: &F) {
        self.optimize_visibility_with(&mut RaycastResult::default(), nav_mesh, next, range, filter);
    }

    /// Like [`optimize_visibility`](Self::optimize_visibility), with a result to work with that can be used again, so
    /// that its list of polygons isn't allocated for every look.
    pub fn optimize_visibility_with<F: QueryFilter>(
        &mut self,
        hit: &mut RaycastResult,
        nav_mesh: &NavMesh,
        next: Vec3,
        range: f64,
        filter: &F,
    ) {
        let (dx, dz) = (next[0] - self.position[0], next[2] - self.position[2]);
        let distance = (dx * dx + dz * dz).sqrt();
        if distance < 0.01 || self.path.is_empty() {
            return;
        }
        // Look a bit further, which helps in open fields that are split into tiles.
        let distance = (distance + 0.01).min(range);
        let goal = scale_and_add(self.position, sub(next, self.position), range / distance);
        nav_mesh.raycast_into(hit, self.first(), self.position, goal, filter);
        if hit.path.len() > 1 && hit.t > 0.99 {
            self.merge_shortcut(&hit.path);
        }
    }

    /// Replaces the start of the path with another way to get to a node on it.
    fn merge_shortcut(&mut self, visited: &[NodeRef]) {
        // The furthest node of the path that was visited.
        let furthest = self
            .path
            .iter()
            .enumerate()
            .rev()
            .find_map(|(i, node_ref)| Some((i, visited.iter().rposition(|other| other == node_ref)?)));
        if let Some((in_path, in_visited)) = furthest
            && in_visited > 0
        {
            self.path.splice(..in_path, visited[..in_visited].iter().copied());
        }
    }
}
