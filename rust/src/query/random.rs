use super::closest::NearestPoly;
use super::filter::QueryFilter;
use super::nav_mesh::{NavMesh, Portal};
use super::node::NodeRef;
use super::search::{CLOSED, NavMeshQuery, OPEN, SearchNode};
use crate::geometry::{distance_pt_seg_sqr_2d, random_point_in_convex_poly};
use crate::math::{Vec3, distance, is_finite, lerp};

/// Picks one of a number of items while visiting them, with a chance in proportion to their weights.
struct Reservoir<T> {
    total: f64,
    picked: Option<T>,
}

impl<T> Reservoir<T> {
    fn new() -> Self {
        Self { total: 0.0, picked: None }
    }

    fn offer(&mut self, item: T, weight: f64, rand: &mut impl FnMut() -> f64) {
        self.total += weight;
        if rand() * self.total <= weight {
            self.picked = Some(item);
        }
    }
}

impl NavMesh {
    /// Picks a random point on the nav mesh. `rand` returns random numbers from 0 to 1.
    ///
    /// This first picks a tile, so points are denser in tiles with less surface. `None` when the tile has no polygon that
    /// passes the filter.
    pub fn find_random_point<F: QueryFilter>(&self, filter: &F, mut rand: impl FnMut() -> f64) -> Option<NearestPoly> {
        let mut tiles = Reservoir::new();
        for tile in self.tiles() {
            tiles.offer(tile, 1.0, &mut rand);
        }
        let tile = tiles.picked?;

        let mut polys = Reservoir::new();
        for poly in 0..tile.poly_count() {
            let node_ref = self.tile_node(tile, poly).node_ref;
            if filter.passes(self, node_ref) {
                polys.offer(node_ref, tile.surface(poly), &mut rand);
            }
        }
        self.random_point_on(polys.picked?, &mut rand)
    }

    fn random_point_on(&self, node_ref: NodeRef, rand: &mut impl FnMut() -> f64) -> Option<NearestPoly> {
        let (tile, poly) = self.poly(node_ref)?;
        let s = rand();
        let t = rand();
        let point = random_point_in_convex_poly(tile.corners(poly), s, t);
        let (position, _) = tile.closest_point(poly, point);
        Some(NearestPoly { node_ref, position })
    }
}

impl NavMeshQuery {
    /// Picks a random point on the polygons that a circle touches and that can be reached from the start.
    /// The point itself can be outside of the circle. `None` when the start isn't valid or doesn't pass the filter.
    pub fn find_random_point_around_circle<F: QueryFilter>(
        &mut self,
        nav_mesh: &NavMesh,
        start_ref: NodeRef,
        center: Vec3,
        radius: f64,
        filter: &F,
        mut rand: impl FnMut() -> f64,
    ) -> Option<NearestPoly> {
        let is_valid = nav_mesh.is_valid(start_ref) && is_finite(center) && radius.is_finite() && radius >= 0.0;
        if !is_valid || !start_ref.is_poly() || !filter.passes(nav_mesh, start_ref) {
            return None;
        }

        let search = &mut self.search;
        search.reset(nav_mesh, true);
        let start = search.add(SearchNode::new(start_ref, 0, center));
        search.push(start);
        let radius_sqr = radius * radius;
        let mut polys = Reservoir::new();

        while let Some(best_index) = search.pop() {
            let best = search.nodes[best_index as usize];
            let Some((tile, poly)) = nav_mesh.poly(best.node_ref) else { continue };
            polys.offer(best.node_ref, tile.surface(poly), &mut rand);

            let parent_ref = best.parent().map(|i| search.nodes[i].node_ref);
            let Some(node) = nav_mesh.node(best.node_ref) else { continue };
            for link in &node.links {
                if Some(link.to) == parent_ref || !link.to.is_poly() || !filter.passes(nav_mesh, link.to) {
                    continue;
                }
                let visited = search.lookup.get(link.to, 0);
                if visited.is_some_and(|index| search.nodes[index as usize].flags & CLOSED != 0) {
                    continue;
                }
                // The portal of the first link to the node.
                let Some((_, &Portal { left, right })) =
                    node.links_with_portals().find(|(first, _)| first.to == link.to)
                else {
                    continue;
                };
                if distance_pt_seg_sqr_2d(center, left, right).0 > radius_sqr {
                    continue;
                }

                let index = visited.unwrap_or_else(|| search.add(SearchNode::new(link.to, 0, lerp(left, right, 0.5))));
                let node = &mut search.nodes[index as usize];
                let total = best.total + distance(best.position, node.position);
                if node.flags & OPEN != 0 && total >= node.total {
                    continue;
                }
                node.parent = best_index;
                node.total = total;
                if node.flags & OPEN != 0 {
                    search.update(index);
                } else {
                    search.push(index);
                }
            }
        }
        nav_mesh.random_point_on(polys.picked?, &mut rand)
    }
}
