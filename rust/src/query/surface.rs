use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use super::search::{CLOSED, NavMeshQuery, Search, SearchNode};
use crate::geometry::distance_pt_seg_sqr_2d;
use crate::math::{Vec3, distance, is_finite, lerp};

/// Where [`NavMeshQuery::move_along_surface`] ended up.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceMove {
    pub position: Vec3,
    pub node_ref: NodeRef,
    /// the polygons between the start and the end, including both
    pub visited: Vec<NodeRef>,
}

impl SurfaceMove {
    /// An empty result, for [`NavMeshQuery::move_along_surface_into`].
    pub fn new() -> Self {
        Self { position: [0.0; 3], node_ref: NodeRef::INVALID, visited: Vec::new() }
    }
}

impl Default for SurfaceMove {
    fn default() -> Self {
        Self::new()
    }
}

impl NavMeshQuery {
    /// Moves towards `end`, sliding along walls. Meant for short distances. `None` when the start or the end isn't valid.
    pub fn move_along_surface<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
    ) -> Option<SurfaceMove> {
        let mut moved = SurfaceMove::new();
        self.move_along_surface_into(&mut moved, nav_mesh, start_ref, start, end, filter).then_some(moved)
    }

    /// Like [`NavMeshQuery::move_along_surface`], writing to a result that can be used again, so that its list of
    /// polygons isn't allocated for every move. Returns whether the start and the end are valid.
    pub fn move_along_surface_into<F: QueryFilter>(
        &mut self,
        out: &mut SurfaceMove,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
    ) -> bool {
        let moved = slide(&mut self.search, &mut out.visited, nav_mesh, start_ref, start, end, filter);
        if let Some((position, node_ref)) = moved {
            out.position = position;
            out.node_ref = node_ref;
        }
        moved.is_some()
    }
}

/// [`NavMeshQuery::move_along_surface`] with the memory to use. Returns the position and its polygon.
#[inline]
pub(crate) fn slide<F: QueryFilter>(
    search: &mut Search,
    visited: &mut Vec<NodeRef>,
    nav_mesh: &NavMesh,
    start_ref: NodeRef,
    start: Vec3,
    end: Vec3,
    filter: &F,
) -> Option<(Vec3, NodeRef)> {
    visited.clear();
    if !nav_mesh.is_valid(start_ref) || !is_finite(start) || !is_finite(end) {
        return None;
    }

    // Most steps are small, and stay inside the polygon.
    if let Some((tile, poly)) = nav_mesh.poly(start_ref)
        && tile.contains(poly, end)
    {
        visited.push(start_ref);
        return Some(([end[0], tile.height(poly, end), end[2]], start_ref));
    }

    // The nodes double as the queue of a breadth-first search.
    search.reset(nav_mesh, true);
    search.add(SearchNode { flags: CLOSED, ..SearchNode::new(start_ref, 0, start) });

    let center = lerp(start, end, 0.5);
    let radius = distance(start, end) / 2.0 + 0.001;
    let radius_sqr = radius * radius;

    let mut best = 0u32;
    let mut min = f64::INFINITY;
    // The ends of the nearest wall, and where the nearest point is between them.
    let mut wall: Option<(&Vec3, &Vec3)> = None;
    let mut wall_t = 0.0;
    let mut end_is_inside = false;

    let mut current = 0;
    while let Some(node) = search.nodes.get(current) {
        let node_ref = node.node_ref;
        let index = current as u32;
        current += 1;
        let Some((tile, poly)) = nav_mesh.poly(node_ref) else { continue };

        if index > 0 && tile.contains(poly, end) {
            best = index;
            end_is_inside = true;
            break;
        }

        let corners = tile.corners(poly);
        let links = nav_mesh.nodes_links(node_ref);
        let mut edge = corners.len() - 1;
        for (next_edge, b) in corners.iter().enumerate() {
            let a = &corners[edge];
            let mut is_wall = true;
            let mut is_near = None;
            for link in links {
                if link.edge as usize != edge || !link.to.is_poly() || !filter.passes(nav_mesh, link.to) {
                    continue;
                }
                is_wall = false;
                if search.lookup.get(link.to, 0).is_some() {
                    continue;
                }
                // Don't go further than needed to reach the end.
                if *is_near.get_or_insert_with(|| distance_pt_seg_sqr_2d(center, *a, *b).0 <= radius_sqr) {
                    let mut neighbour = SearchNode::new(link.to, 0, [0.0; 3]);
                    neighbour.flags = CLOSED;
                    neighbour.parent = index;
                    search.add(neighbour);
                }
            }
            if is_wall {
                let (distance, t) = distance_pt_seg_sqr_2d(end, *a, *b);
                if distance < min {
                    min = distance;
                    best = index;
                    wall = Some((a, b));
                    wall_t = t;
                }
            }
            edge = next_edge;
        }
    }

    let node_ref = search.nodes[best as usize].node_ref;
    search.trace_into(best, visited);
    let on_poly = nav_mesh.poly(node_ref);
    if end_is_inside && let Some((tile, poly)) = on_poly {
        return Some(([end[0], tile.height(poly, end), end[2]], node_ref));
    }
    let mut position = wall.map_or(start, |(a, b)| lerp(*a, *b, wall_t));
    if let Some((tile, poly)) = on_poly
        && tile.contains(poly, position)
    {
        position[1] = tile.height(poly, position);
    }
    Some((position, node_ref))
}
