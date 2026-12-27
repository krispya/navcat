use super::nav_mesh::{NavMesh, Portal};
use super::node::{NodeKind, NodeRef};
use crate::geometry::{distance_pt_seg_sqr_2d, intersect_seg_seg_2d, tri_area_2d};
use crate::math::{Vec3, equals, is_finite, lerp};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathPoint {
    pub position: Vec3,
    /// The node that is entered at this point. A straight path that ends in the middle of a corner has none there.
    pub node_ref: Option<NodeRef>,
    /// what kind of node is entered here
    pub kind: NodeKind,
    /// the end of the path
    pub is_end: bool,
}

impl PathPoint {
    /// Whether an off-mesh connection starts here. The next point is where it ends.
    pub fn is_off_mesh_start(&self) -> bool {
        self.kind == NodeKind::OffMeshConnection
    }
}

/// Which polygon edges get a point where the path crosses them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Crossings {
    #[default]
    None,
    All,
    /// only edges between polygons with a different area
    Areas,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct StraightPathOptions {
    pub max_points: Option<usize>,
    pub crossings: Crossings,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct StraightPath {
    pub points: Vec<PathPoint>,
    /// The path stops before the end, because the nodes aren't connected.
    pub partial: bool,
    /// The path stops because of `max_points`.
    pub max_points_reached: bool,
}

/// The path is finished, because there is no space for more points or the end was added.
struct Finished;

struct Builder<'a> {
    nav_mesh: &'a NavMesh,
    nodes: &'a [NodeRef],
    points: &'a mut Vec<PathPoint>,
    partial: bool,
    max_points_reached: bool,
    options: StraightPathOptions,
}

impl Builder<'_> {
    fn add(&mut self, position: Vec3, node_ref: Option<NodeRef>, kind: NodeKind, is_end: bool) -> Result<(), Finished> {
        // Off-mesh connections always get points of their own.
        if let Some(last) = self.points.last_mut()
            && last.kind == NodeKind::Poly
            && kind == NodeKind::Poly
            && equals(last.position, position)
        {
            last.node_ref = node_ref;
            return Ok(());
        }

        self.points.push(PathPoint { position, node_ref, kind, is_end });
        if self.options.max_points.is_some_and(|max| self.points.len() >= max) {
            self.max_points_reached = true;
            return Err(Finished);
        }
        if is_end { Err(Finished) } else { Ok(()) }
    }

    /// Adds points where the segment from the last point to `end` crosses the edges between nodes.
    fn add_crossings(&mut self, first: usize, last: usize, end: Vec3) -> Result<(), Finished> {
        let start = match self.points.last() {
            Some(point) if self.options.crossings != Crossings::None => point.position,
            _ => return Ok(()),
        };
        for i in first..last {
            let (from, to) = (self.nodes[i], self.nodes[i + 1]);
            if self.options.crossings == Crossings::Areas {
                let area = |node_ref| self.nav_mesh.node(node_ref).map(|node| node.area);
                if area(from) == area(to) {
                    continue;
                }
            }
            let Some((_, &Portal { left, right })) = self.nav_mesh.link_with_portal(from, to) else { break };
            if let Some((_, t)) = intersect_seg_seg_2d(start, end, left, right)
                && let Err(finished) = self.add(lerp(left, right, t), Some(to), to.kind(), false)
            {
                self.partial = true;
                return Err(finished);
            }
        }
        Ok(())
    }
}

/// One side of the funnel.
#[derive(Clone, Copy)]
struct Side {
    position: Vec3,
    node_ref: Option<NodeRef>,
    kind: NodeKind,
    index: usize,
}

impl NavMesh {
    /// Finds the shortest line through a path of nodes, with a point at every corner ("string pulling").
    ///
    /// The start and end are moved into the first and last node. `None` when the path is empty, or when one of those isn't
    /// a polygon.
    pub fn find_straight_path(
        &self,
        start: Vec3,
        end: Vec3,
        nodes: &[NodeRef],
        options: StraightPathOptions,
    ) -> Option<StraightPath> {
        let mut path = StraightPath { points: Vec::with_capacity(8), ..StraightPath::default() };
        self.find_straight_path_into(&mut path, start, end, nodes, options).then_some(path)
    }

    /// Like [`NavMesh::find_straight_path`], writing to a path that can be used again, so that its points aren't
    /// allocated for every path. Returns whether there is a path; if not, what is in `out` has no meaning.
    pub fn find_straight_path_into(
        &self,
        out: &mut StraightPath,
        start: Vec3,
        end: Vec3,
        nodes: &[NodeRef],
        options: StraightPathOptions,
    ) -> bool {
        let flags = self.straight_points_into(&mut out.points, start, end, nodes, options);
        (out.partial, out.max_points_reached) = flags.unwrap_or_default();
        flags.is_some()
    }

    /// Replaces `points` with those of a straight path. Returns whether it stops before the end, and whether it stops
    /// because of `max_points`. `None` when there is no path.
    #[inline]
    pub(crate) fn straight_points_into(
        &self,
        points: &mut Vec<PathPoint>,
        start: Vec3,
        end: Vec3,
        nodes: &[NodeRef],
        options: StraightPathOptions,
    ) -> Option<(bool, bool)> {
        points.clear();
        let (&first, &last) = (nodes.first()?, nodes.last()?);
        if !is_finite(start) || !is_finite(end) {
            return None;
        }
        let start = self.closest_point_on_poly_boundary(first, start)?;
        let end_position = self.closest_point_on_poly_boundary(last, end)?;

        let mut builder = Builder { nav_mesh: self, nodes, points, partial: false, max_points_reached: false, options };
        if builder.add(start, Some(first), first.kind(), false).is_err() {
            builder.partial = true;
        } else {
            // Errors only mean that the path was finished early.
            let _ = self.pull_string(&mut builder, start, end, end_position)?;
        }
        Some((builder.partial, builder.max_points_reached))
    }

    /// `None` when a node of the path doesn't exist.
    fn pull_string(
        &self,
        builder: &mut Builder,
        start: Vec3,
        requested_end: Vec3,
        end: Vec3,
    ) -> Option<Result<(), Finished>> {
        macro_rules! attempt {
            ($result:expr) => {
                if let Err(finished) = $result {
                    return Some(Err(finished));
                }
            };
        }

        let nodes = builder.nodes;
        let count = nodes.len();
        if count > 1 {
            let side =
                |position, node_ref, index| Side { position, node_ref: Some(node_ref), kind: NodeKind::Poly, index };
            let mut apex = start;
            let mut apex_index = 0;
            let mut left = side(start, nodes[0], 0);
            let mut right = left;
            // Whether the sides are still where the funnel starts, which is cheaper to know than to compare.
            let mut is_left_at_apex = true;
            let mut is_right_at_apex = true;

            let mut i = 0;
            while i < count {
                let next = nodes.get(i + 1).copied();
                let (portal_left, portal_right) = match next {
                    None => (end, end),
                    Some(to) => {
                        let Some((_, &Portal { left: portal_left, right: portal_right })) =
                            self.link_with_portal(nodes[i], to)
                        else {
                            // The path is broken here: go as far as possible.
                            let end = self.closest_point_on_poly_boundary(nodes[i], requested_end)?;
                            builder.partial = true;
                            attempt!(builder.add_crossings(apex_index, i, end));
                            let _ = builder.add(end, Some(nodes[i]), nodes[i].kind(), false);
                            return Some(Err(Finished));
                        };

                        // When starting right at the edge, skip it.
                        if i == 0 && to.is_poly() && distance_pt_seg_sqr_2d(apex, portal_left, portal_right).0 < 1e-6 {
                            i += 1;
                            continue;
                        }

                        if !to.is_poly() {
                            let (from, landing, landing_ref) = self.off_mesh_crossing(nodes[i], to)?;
                            attempt!(builder.add_crossings(apex_index, i, from));

                            // Go around the last corner before the connection.
                            let last = builder.points.last()?.position;
                            if !equals(last, right.position) && !equals(last, left.position) {
                                let right_area = tri_area_2d(last, right.position, from);
                                let left_area = tri_area_2d(last, left.position, from);
                                if right_area <= 0.0 && left_area < 0.0 {
                                    attempt!(builder.add(left.position, left.node_ref, left.kind, false));
                                } else if left_area >= 0.0 && right_area > 0.0 {
                                    attempt!(builder.add(right.position, right.node_ref, right.kind, false));
                                }
                            }

                            attempt!(builder.add(from, Some(to), NodeKind::OffMeshConnection, false));
                            attempt!(builder.add(landing, Some(landing_ref), NodeKind::Poly, false));

                            // Start over from the other end.
                            i += 1;
                            apex = landing;
                            apex_index = i;
                            left = side(landing, landing_ref, i);
                            right = left;
                            is_left_at_apex = true;
                            is_right_at_apex = true;
                            continue;
                        }
                        (portal_left, portal_right)
                    }
                };
                let kind = next.map_or(NodeKind::Poly, NodeRef::kind);

                // Narrow the funnel, or go around the corner when one side crosses the other.
                let mut corner = None;
                if tri_area_2d(apex, right.position, portal_right) <= 0.0 {
                    if is_right_at_apex
                        || tri_area_2d(apex, left.position, portal_right) > 0.0
                        || equals(apex, right.position)
                    {
                        is_right_at_apex = false;
                        right = Side { position: portal_right, node_ref: next, kind, index: i };
                    } else {
                        corner = Some(left);
                    }
                }
                if corner.is_none() && tri_area_2d(apex, left.position, portal_left) >= 0.0 {
                    if is_left_at_apex
                        || tri_area_2d(apex, right.position, portal_left) < 0.0
                        || equals(apex, left.position)
                    {
                        is_left_at_apex = false;
                        left = Side { position: portal_left, node_ref: next, kind, index: i };
                    } else {
                        corner = Some(right);
                    }
                }

                if let Some(corner) = corner {
                    attempt!(builder.add_crossings(apex_index, corner.index, corner.position));
                    let kind = if corner.node_ref.is_some() { corner.kind } else { NodeKind::Poly };
                    attempt!(builder.add(corner.position, corner.node_ref, kind, corner.node_ref.is_none()));
                    apex = corner.position;
                    apex_index = corner.index;
                    left.position = apex;
                    left.index = apex_index;
                    right.position = apex;
                    right.index = apex_index;
                    is_left_at_apex = true;
                    is_right_at_apex = true;
                    i = apex_index;
                }
                i += 1;
            }
            attempt!(builder.add_crossings(apex_index, count - 1, end));
        }
        Some(builder.add(end, nodes.last().copied(), NodeKind::Poly, true))
    }
}
