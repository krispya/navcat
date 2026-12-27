use super::closest::NearestPoly;
use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::{NodeKind, NodeRef};
use super::search::NavMeshQuery;
use super::straight_path::{PathPoint, StraightPathOptions};
use super::surface::slide;
use crate::math::{Vec3, length, scale_and_add, sub};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathError {
    /// there is no polygon near the start
    StartNotFound,
    /// there is no polygon near the end
    EndNotFound,
    /// the path between them can't be followed
    PathNotFound,
}

impl std::fmt::Display for PathError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::StartNotFound => "no polygon near the start",
            Self::EndNotFound => "no polygon near the end",
            Self::PathNotFound => "no path between the start and the end",
        })
    }
}

impl std::error::Error for PathError {}

#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    pub points: Vec<PathPoint>,
    /// Whether the path goes all the way to the end. If not, it goes as near as possible.
    pub complete: bool,
    /// the nodes the path goes through
    pub nodes: Vec<NodeRef>,
    /// the start on the nav mesh
    pub start: NearestPoly,
    /// the end on the nav mesh
    pub end: NearestPoly,
}

impl Path {
    /// An empty path, for [`NavMeshQuery::find_path_into`] and [`NavMeshQuery::find_smooth_path_into`].
    pub fn new() -> Self {
        let nowhere = NearestPoly { node_ref: NodeRef::INVALID, position: [0.0; 3] };
        Self { points: Vec::new(), complete: false, nodes: Vec::new(), start: nowhere, end: nowhere }
    }
}

impl Default for Path {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SmoothPathOptions {
    /// the distance between points
    pub step_size: f64,
    /// how close to get to corners
    pub slop: f64,
    pub max_points: usize,
    /// see [`NavMeshQuery::find_node_path`]
    pub raycast_distance: f64,
}

impl NavMeshQuery {
    /// Finds a path between two positions, with a point at every corner.
    ///
    /// The start and end can be up to `half_extents` away from the nav mesh. See [`find_node_path`](Self::find_node_path)
    /// for `raycast_distance`.
    pub fn find_path<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start: Vec3,
        end: Vec3,
        half_extents: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> Result<Path, PathError> {
        let mut path = Path { points: Vec::with_capacity(8), ..Path::new() };
        self.find_path_into(&mut path, nav_mesh, start, end, half_extents, filter, raycast_distance)?;
        Ok(path)
    }

    /// Like [`NavMeshQuery::find_path`], writing to a path that can be used again, so that its points and nodes aren't
    /// allocated for every path. After an error, what is in `out` has no meaning.
    pub fn find_path_into<F: QueryFilter>(
        &mut self,
        out: &mut Path,
        nav_mesh: &NavMesh,
        start: Vec3,
        end: Vec3,
        half_extents: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> Result<(), PathError> {
        self.find_nodes(out, nav_mesh, start, end, half_extents, filter, raycast_distance)?;
        let (from, to) = (out.start.position, out.end.position);
        let (partial, _) = nav_mesh
            .straight_points_into(&mut out.points, from, to, &out.nodes, StraightPathOptions::default())
            .ok_or(PathError::PathNotFound)?;
        out.complete &= !partial;
        Ok(())
    }

    /// Finds a path without its points.
    fn find_nodes<F: QueryFilter>(
        &mut self,
        out: &mut Path,
        nav_mesh: &NavMesh,
        start: Vec3,
        end: Vec3,
        half_extents: Vec3,
        filter: &F,
        raycast_distance: f64,
    ) -> Result<(), PathError> {
        out.points.clear();
        out.nodes.clear();
        out.complete = false;
        out.start = nav_mesh.find_nearest_poly(start, half_extents, filter).ok_or(PathError::StartNotFound)?;
        out.end = nav_mesh.find_nearest_poly(end, half_extents, filter).ok_or(PathError::EndNotFound)?;
        let (from, to) = (out.start, out.end);
        let (a, b) = (from.position, to.position);
        out.complete = self
            .search_nodes_into(&mut out.nodes, nav_mesh, from.node_ref, to.node_ref, a, b, filter, raycast_distance)
            .ok_or(PathError::PathNotFound)?;
        Ok(())
    }

    /// Finds a path between two positions that follows the height of the surface, by moving along it in small steps.
    pub fn find_smooth_path<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start: Vec3,
        end: Vec3,
        half_extents: Vec3,
        filter: &F,
        options: SmoothPathOptions,
    ) -> Result<Path, PathError> {
        let mut path = Path::new();
        self.find_smooth_path_into(&mut path, nav_mesh, start, end, half_extents, filter, options)?;
        Ok(path)
    }

    /// Like [`NavMeshQuery::find_smooth_path`], writing to a path that can be used again, so that its points and nodes
    /// aren't allocated for every path. After an error, what is in `out` has no meaning.
    pub fn find_smooth_path_into<F: QueryFilter>(
        &mut self,
        out: &mut Path,
        nav_mesh: &NavMesh,
        start: Vec3,
        end: Vec3,
        half_extents: Vec3,
        filter: &F,
        options: SmoothPathOptions,
    ) -> Result<(), PathError> {
        let SmoothPathOptions { step_size, slop, max_points, raycast_distance } = options;
        self.find_nodes(out, nav_mesh, start, end, half_extents, filter, raycast_distance)?;
        let path = out;
        let Self { search, steer: corners, visited, corridor } = self;
        let target = path.end;
        let mut position = path.start.position;
        corridor.clear();
        corridor.extend_from_slice(&path.nodes);
        let point = |position, node_ref, kind, is_end| PathPoint { position, node_ref: Some(node_ref), kind, is_end };
        path.points.push(point(position, path.start.node_ref, NodeKind::Poly, false));

        while !corridor.is_empty() && path.points.len() < max_points {
            let Some(steer) = steer_target(corners, nav_mesh, position, target.position, slop, corridor) else { break };

            let delta = sub(steer.position, position);
            let distance = length(delta);
            let scale = if distance > 0.0 { step_size.min(distance) / distance } else { 0.0 };
            let step = scale_and_add(position, delta, scale);
            let Some((moved, _)) = slide(search, visited, nav_mesh, corridor[0], position, step, filter) else { break };
            merge_corridor_start_moved(corridor, visited, MAX_CORRIDOR);
            fixup_shortcuts(corridor, nav_mesh);
            position = moved;

            if in_range(position, steer.position, slop, 1.0) {
                if steer.is_end {
                    path.points.push(point(target.position, target.node_ref, NodeKind::Poly, true));
                    break;
                }
                if let (true, Some(connection)) = (steer.is_off_mesh_start(), steer.node_ref) {
                    // Continue on the other side of the connection.
                    let index = corridor.iter().position(|&node_ref| node_ref == connection);
                    let previous = corridor[index.map_or(corridor.len(), |i| i.max(1)) - 1];
                    corridor.drain(..index.map_or(corridor.len(), |i| i + 1));
                    if let Some((_, landing, _)) = nav_mesh.off_mesh_crossing(previous, connection) {
                        path.points.push(point(position, connection, NodeKind::OffMeshConnection, false));
                        position = landing;
                    }
                }
            }

            if path.points.len() < max_points {
                let node_ref = corridor.first().copied().unwrap_or(target.node_ref);
                path.points.push(point(position, node_ref, NodeKind::Poly, false));
            }
        }
        Ok(())
    }
}

const MAX_CORRIDOR: usize = 256;

/// The next corner that isn't right at the start, or the next off-mesh connection. `corners` is memory to work in.
fn steer_target(
    corners: &mut Vec<PathPoint>,
    nav_mesh: &NavMesh,
    start: Vec3,
    end: Vec3,
    min_distance: f64,
    nodes: &[NodeRef],
) -> Option<PathPoint> {
    let options = StraightPathOptions { max_points: Some(3), ..StraightPathOptions::default() };
    nav_mesh.straight_points_into(corners, start, end, nodes, options)?;
    corners
        .iter()
        .copied()
        .find(|point| point.is_off_mesh_start() || !in_range(point.position, start, min_distance, 1000.0))
}

fn in_range(a: Vec3, b: Vec3, radius: f64, height: f64) -> bool {
    let d = sub(b, a);
    d[0] * d[0] + d[2] * d[2] < radius * radius && d[1].abs() < height
}

/// Updates the start of a path after moving through the `visited` nodes.
pub(crate) fn merge_corridor_start_moved(path: &mut Vec<NodeRef>, visited: &[NodeRef], max_nodes: usize) {
    // Mostly the first node is the only one that was visited.
    if let (&[only], Some(first)) = (visited, path.first())
        && only == *first
        && !path[1..].contains(&only)
    {
        path.truncate(max_nodes);
        return;
    }
    // The furthest node of the path that was visited.
    let furthest = path
        .iter()
        .enumerate()
        .rev()
        .find_map(|(i, node_ref)| Some((i, visited.iter().rposition(|other| other == node_ref)?)));
    let Some((in_path, in_visited)) = furthest else { return };

    // Replace everything up to that node with the way back to it.
    path.splice(..=in_path, visited[in_visited..].iter().rev().copied());
    path.truncate(max_nodes);
}

/// Cuts out a small detour, where a node a bit further along the path is also next to the first one. That happens when
/// moving along the edge of a tile.
fn fixup_shortcuts(path: &mut Vec<NodeRef>, nav_mesh: &NavMesh) {
    const MAX_LOOK_AHEAD: usize = 6;
    const MAX_NEIGHBOURS: usize = 16;
    if path.len() < 3 {
        return;
    }
    let links = nav_mesh.nodes_links(path[0]);
    let links = &links[..links.len().min(MAX_NEIGHBOURS)];
    let last = path.len().min(MAX_LOOK_AHEAD);
    if let Some(cut) = (2..last).rev().find(|&i| links.iter().any(|link| link.to == path[i])) {
        path.drain(1..cut);
    }
}
