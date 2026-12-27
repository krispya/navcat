use super::filter::QueryFilter;
use super::nav_mesh::{INTERNAL_LINK, NavMesh};
use super::node::NodeRef;
use crate::geometry::intersect_segment_poly_2d;
use crate::math::{Vec3, is_finite, normalize, scale_and_add, sub};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RaycastResult {
    /// How far along the ray a wall was hit, from 0 to 1. [`f64::MAX`] when the end was reached.
    pub t: f64,
    /// points away from the wall
    pub hit_normal: Vec3,
    /// the edge of the last polygon that was hit
    pub hit_edge: Option<usize>,
    /// the polygons the ray went through
    pub path: Vec<NodeRef>,
    /// the cost of moving along the ray, only for [`NavMesh::raycast_with_costs`]
    pub path_cost: f64,
}

impl RaycastResult {
    /// Whether the ray hit a wall before reaching the end.
    pub fn is_hit(&self) -> bool {
        self.t < 1.0
    }
}

/// A [`RaycastResult`] without the path.
#[derive(Default)]
pub(crate) struct RayHit {
    pub t: f64,
    pub normal: Vec3,
    pub edge: Option<usize>,
    pub cost: f64,
}

impl NavMesh {
    /// Moves along the surface of the nav mesh in a straight line, until the end or a wall is reached.
    ///
    /// The height of the end position is ignored. Meant for short distances.
    pub fn raycast<F: QueryFilter>(&self, start_ref: NodeRef, start: Vec3, end: Vec3, filter: &F) -> RaycastResult {
        let mut result = RaycastResult::default();
        self.collect_raycast::<false, F>(&mut result, start_ref, start, end, filter, None);
        result
    }

    /// Like [`NavMesh::raycast`], writing to a result that can be used again, so that its list of polygons isn't
    /// allocated for every ray.
    pub fn raycast_into<F: QueryFilter>(
        &self,
        result: &mut RaycastResult,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
    ) {
        self.collect_raycast::<false, F>(result, start_ref, start, end, filter, None);
    }

    /// Like [`NavMesh::raycast`], and adds up the cost of moving along the ray. `previous` is the node before the start,
    /// for filters whose cost depends on it.
    pub fn raycast_with_costs<F: QueryFilter>(
        &self,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        previous: Option<NodeRef>,
    ) -> RaycastResult {
        let mut result = RaycastResult::default();
        self.collect_raycast::<true, F>(&mut result, start_ref, start, end, filter, previous);
        result
    }

    fn collect_raycast<const COSTS: bool, F: QueryFilter>(
        &self,
        result: &mut RaycastResult,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        previous: Option<NodeRef>,
    ) {
        let path = &mut result.path;
        path.clear();
        let hit = if self.is_valid(start_ref) && is_finite(start) && is_finite(end) {
            self.cast_ray::<COSTS, F>(start_ref, start, end, filter, previous, |node_ref| path.push(node_ref))
        } else {
            RayHit::default()
        };
        result.t = hit.t;
        result.hit_normal = hit.normal;
        result.hit_edge = hit.edge;
        result.path_cost = hit.cost;
    }

    /// Calls `visit` with each polygon the ray enters.
    #[inline]
    pub(crate) fn cast_ray<const COSTS: bool, F: QueryFilter>(
        &self,
        start_ref: NodeRef,
        start: Vec3,
        end: Vec3,
        filter: &F,
        mut previous: Option<NodeRef>,
        mut visit: impl FnMut(NodeRef),
    ) -> RayHit {
        let mut hit = RayHit::default();
        let mut current = start_ref;
        let mut position = start;

        while let Some((tile, poly)) = self.poly(current) {
            let corners = tile.corners(poly);
            // Not in the polygon at all: report how far it got before.
            let Some(crossing) = intersect_segment_poly_2d(start, end, corners) else { return hit };
            hit.edge = crossing.edge_max;
            hit.t = hit.t.max(crossing.t_max);
            visit(current);

            let Some(edge) = crossing.edge_max else {
                hit.t = f64::MAX;
                if COSTS {
                    hit.cost += filter.cost(self, position, end, previous, current, None);
                }
                return hit;
            };
            let (a, b) = (corners[edge], corners[if edge + 1 == corners.len() { 0 } else { edge + 1 }]);

            // The portals are only read for links over a part of an edge, so this goes over the links alone.
            let node = &self.nodes[current.index()];
            let next = node.links.iter().enumerate().find(|&(i, link)| {
                if link.edge as usize != edge
                    || !link.to.is_poly()
                    || self.poly(link.to).is_none()
                    || !filter.passes(self, link.to)
                {
                    return false;
                }
                if link.side == INTERNAL_LINK || !link.is_partial() {
                    return true;
                }
                // The link covers a part of the edge: check that the ray goes through it.
                let axis = if link.side % 4 == 0 { 2 } else { 0 };
                let portal = &node.portals[i];
                let (l0, l1) = (portal.left[axis], portal.right[axis]);
                let v = start[axis] + (end[axis] - start[axis]) * crossing.t_max;
                v >= l0.min(l1) && v <= l0.max(l1)
            });

            let Some((_, next)) = next else {
                hit.normal = normalize([b[2] - a[2], 0.0, -(b[0] - a[0])]);
                if COSTS {
                    let reached = scale_and_add(start, sub(end, start), hit.t);
                    hit.cost += filter.cost(self, position, reached, previous, current, None);
                }
                return hit;
            };

            if COSTS {
                // Use the height of the edge where it is crossed.
                let mut reached = scale_and_add(start, sub(end, start), hit.t);
                let edge = sub(b, a);
                let from_a = sub(reached, a);
                let axis = if edge[0] * edge[0] > edge[2] * edge[2] { 0 } else { 2 };
                reached[1] = a[1] + edge[1] * (from_a[axis] / edge[axis]);
                hit.cost += filter.cost(self, position, reached, previous, current, Some(next.to));
                position = reached;
            }

            previous = Some(current);
            current = next.to;
        }
        hit
    }

    #[inline(always)]
    pub(crate) fn nodes_links(&self, node_ref: NodeRef) -> &[super::nav_mesh::Link] {
        self.node(node_ref).map_or(&[], |node| &node.links)
    }
}
