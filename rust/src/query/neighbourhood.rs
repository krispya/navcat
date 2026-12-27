use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use super::search::{NavMeshQuery, SearchNode};
use super::tile::{NEI_EXTERNAL, NEI_WALL};
use crate::geometry::{distance_pt_seg_sqr_2d, overlap_poly_poly_2d};
use crate::math::{Vec3, is_finite, lerp};

/// A part of an edge on the side of a tile that leads to `to`, from 0 to 255 along the edge. A wall has [`NEI_WALL`].
#[derive(Clone, Copy)]
struct Opening {
    min: i32,
    max: i32,
    to: NodeRef,
}

/// The parts of an edge that lead to other tiles, ordered along the edge. An edge mostly has a few, which fit without
/// allocating.
struct Openings {
    few: [Opening; 8],
    count: usize,
    /// all of them, when there are more
    many: Vec<Opening>,
}

impl Openings {
    fn new() -> Self {
        Self { few: [Opening { min: 0, max: 0, to: NEI_WALL }; 8], count: 0, many: Vec::new() }
    }

    fn clear(&mut self) {
        self.count = 0;
        self.many.clear();
    }

    fn insert(&mut self, opening: Opening) {
        let Self { few, count, many } = self;
        if many.is_empty() && *count < few.len() {
            let index = few[..*count].iter().position(|other| opening.max <= other.min).unwrap_or(*count);
            few.copy_within(index..*count, index + 1);
            few[index] = opening;
            *count += 1;
            return;
        }
        if many.is_empty() {
            many.extend_from_slice(&few[..*count]);
        }
        let index = many.iter().position(|other| opening.max <= other.min).unwrap_or(many.len());
        many.insert(index, opening);
    }

    fn as_slice(&self) -> &[Opening] {
        if self.many.is_empty() { &self.few[..self.count] } else { &self.many }
    }
}

/// A part of the outline of a polygon.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallSegment {
    pub start: Vec3,
    pub end: Vec3,
    /// what the segment leads to, or `None` for a wall
    pub node_ref: Option<NodeRef>,
}

impl NavMeshQuery {
    /// Finds the polygons that a circle touches and that are connected to the start, leaving out polygons that overlap
    /// others in the xz plane. Meant for small circles. `None` when the start isn't valid.
    pub fn find_local_neighbourhood<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        center: Vec3,
        radius: f64,
        filter: &F,
    ) -> Option<Vec<NodeRef>> {
        let mut found = Vec::new();
        self.find_local_neighbourhood_into(&mut found, nav_mesh, start_ref, center, radius, filter).then_some(found)
    }

    /// Like [`NavMeshQuery::find_local_neighbourhood`], replacing the contents of `found`. Returns whether the start is
    /// valid.
    pub fn find_local_neighbourhood_into<F: QueryFilter>(
        &mut self,
        found: &mut Vec<NodeRef>,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        center: Vec3,
        radius: f64,
        filter: &F,
    ) -> bool {
        found.clear();
        if !nav_mesh.is_valid(start_ref) || !is_finite(center) || !radius.is_finite() || radius < 0.0 {
            return false;
        }
        let search = &mut self.search;
        search.reset(nav_mesh, true);
        search.add(SearchNode::new(start_ref, 0, center));
        let radius_sqr = radius * radius;

        // The result doubles as the queue of a breadth-first search.
        found.push(start_ref);
        let mut current = 0;
        while let Some(&node_ref) = found.get(current) {
            current += 1;
            let Some(node) = nav_mesh.node(node_ref) else { continue };
            let links = &node.links[..];
            for link in links {
                if search.lookup.get(link.to, 0).is_some() || !link.to.is_poly() || !filter.passes(nav_mesh, link.to) {
                    continue;
                }
                let Some((tile, poly)) = nav_mesh.poly(link.to) else { continue };
                // The portal of the first link to the node.
                let Some((_, portal)) = node.links_with_portals().find(|(first, _)| first.to == link.to) else {
                    continue;
                };
                if distance_pt_seg_sqr_2d(center, portal.left, portal.right).0 > radius_sqr {
                    continue;
                }
                search.add(SearchNode::new(link.to, 0, center));

                // Connected polygons don't overlap.
                let corners = tile.corners(poly);
                let overlaps = found.iter().any(|&other| {
                    !links.iter().any(|link| link.to == other)
                        && nav_mesh
                            .poly(other)
                            .is_some_and(|(tile, poly)| overlap_poly_poly_2d(corners, tile.corners(poly)))
                });
                if !overlaps {
                    found.push(link.to);
                }
            }
        }
        true
    }
}

impl NavMesh {
    /// The walls around a polygon, including edges to neighbours that don't pass the filter. With `include_portals`, also
    /// the parts of its outline that lead to other polygons. `None` when the reference isn't to a polygon.
    pub fn wall_segments<F: QueryFilter>(
        &self,
        node_ref: NodeRef,
        filter: &F,
        include_portals: bool,
    ) -> Option<Vec<WallSegment>> {
        let mut segments = Vec::with_capacity(8);
        self.wall_segments_into(node_ref, filter, include_portals, &mut segments).then_some(segments)
    }

    /// Like [`NavMesh::wall_segments`], adding to a list that can be used again. Returns whether the reference is to a
    /// polygon.
    pub fn wall_segments_into<F: QueryFilter>(
        &self,
        node_ref: NodeRef,
        filter: &F,
        include_portals: bool,
        out: &mut Vec<WallSegment>,
    ) -> bool {
        let Some((tile, poly)) = self.poly(node_ref) else { return false };
        let neighbours = tile.neighbours(poly);

        let mut openings = None;
        for i in 0..neighbours.len() {
            let edge = if i == 0 { neighbours.len() - 1 } else { i - 1 };
            let (start, end) = tile.edge(poly, edge);
            let nei = neighbours[edge];

            if nei != NEI_EXTERNAL {
                let neighbour = (nei != NEI_WALL && filter.passes(self, nei)).then_some(nei);
                if neighbour.is_none() || include_portals {
                    out.push(WallSegment { start, end, node_ref: neighbour });
                }
                continue;
            }

            let openings = openings.get_or_insert_with(Openings::new);
            openings.clear();
            for link in self.nodes_links(node_ref) {
                if link.edge as usize == edge && self.poly(link.to).is_some() && filter.passes(self, link.to) {
                    openings.insert(Opening { min: link.bmin as i32, max: link.bmax as i32, to: link.to });
                }
            }
            openings.insert(Opening { min: -1, max: 0, to: NEI_WALL });
            openings.insert(Opening { min: 255, max: 256, to: NEI_WALL });

            let mut add = |min: i32, max: i32, node_ref: Option<NodeRef>| {
                let at = |t: i32| lerp(start, end, t as f64 / 255.0);
                out.push(WallSegment { start: at(min), end: at(max), node_ref });
            };
            for pair in openings.as_slice().windows(2) {
                let (before, Opening { min, max, to }) = (pair[0], pair[1]);
                if include_portals && to != NEI_WALL {
                    add(min, max, Some(to));
                }
                if before.max != min {
                    add(before.max, min, None);
                }
            }
        }
        true
    }
}
