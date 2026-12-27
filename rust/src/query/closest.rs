use super::bv_tree::{BV_LIMIT, BvBox, GUARD, pack};
use super::filter::QueryFilter;
use super::nav_mesh::NavMesh;
use super::node::NodeRef;
use super::tile::Tile;
use crate::geometry::distance_pt_seg_sqr_2d;
use crate::math::{Box3, Vec3, distance_sqr, is_finite, lerp};

/// Slack on the distance to the bounds of a polygon, so that a rounding error can't wrongly skip it.
const BOUNDS_SLACK: f64 = 1e-3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NearestPoly {
    pub node_ref: NodeRef,
    /// the closest point on the polygon
    pub position: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosestPoint {
    pub position: Vec3,
    /// whether the point is straight above or below the polygon
    pub is_over_poly: bool,
}

/// The query box in the units of the bounding volume tree of the tile.
#[inline]
fn quantize(tile: &Tile, bounds: &Box3) -> BvBox {
    let q = tile.bv_tree.quant_factor;
    let relative = |i: usize| bounds[i].min(tile.bounds[i % 3 + 3]).max(tile.bounds[i % 3]) - tile.bounds[i % 3];
    let min = |i: usize| ((q * relative(i)).floor() as i64 & 0xfffe) as u32;
    let max = |i: usize| ((q * relative(i) + 1.0).floor() as i64 | 1) as u32;
    BvBox {
        min: pack(min(0), min(2)),
        max: pack(max(3), max(5)) | GUARD,
        y: pack(max(4), BV_LIMIT.wrapping_sub(min(1))) | GUARD,
    }
}

impl NavMesh {
    /// Finds the polygon nearest to `center`, among those that touch the box of `half_extents` around it.
    ///
    /// Polygons straight above or below that are within the walkable climb count as having no distance.
    pub fn find_nearest_poly<F: QueryFilter>(
        &self,
        center: Vec3,
        half_extents: Vec3,
        filter: &F,
    ) -> Option<NearestPoly> {
        let bounds = [
            center[0] - half_extents[0],
            center[1] - half_extents[1],
            center[2] - half_extents[2],
            center[0] + half_extents[0],
            center[1] + half_extents[1],
            center[2] + half_extents[2],
        ];
        let mut nearest = (f64::MAX, None);
        for tile in self.tiles_in([bounds[0], bounds[2]], [bounds[3], bounds[5]]) {
            self.find_nearest_in_tile(tile, center, &bounds, filter, &mut nearest);
        }
        nearest.1
    }

    #[inline]
    fn find_nearest_in_tile<F: QueryFilter>(
        &self,
        tile: &Tile,
        center: Vec3,
        bounds: &Box3,
        filter: &F,
        nearest: &mut (f64, Option<NearestPoly>),
    ) {
        let q = tile.bv_tree.quant_factor;
        let query = quantize(tile, bounds);
        let cx = (center[0] - tile.bounds[0]) * q;
        let cz = (center[2] - tile.bounds[2]) * q;
        let scale = 1.0 / q;

        let tree = &tile.bv_tree.nodes[..];
        let mut i = 0;
        while let Some(bv_node) = tree.get(i) {
            let next = bv_node.index;
            let mut bounds_distance = f64::INFINITY;
            if bv_node.overlaps(&query) {
                // Everything below a node is at least this far away. The bounds were rounded inwards by up to a cell.
                let before_x = (bv_node.min & BV_LIMIT) as f64 - cx;
                let after_x = cx - (bv_node.max & BV_LIMIT) as f64;
                let before_z = (bv_node.min >> 16) as f64 - cz;
                let after_z = cz - ((bv_node.max >> 16) & BV_LIMIT) as f64;
                let dx = ((before_x.max(after_x) - 1.0) * scale - BOUNDS_SLACK).max(0.0);
                let dz = ((before_z.max(after_z) - 1.0) * scale - BOUNDS_SLACK).max(0.0);
                bounds_distance = dx * dx + dz * dz;
            }
            // Also skips nodes that don't overlap.
            if bounds_distance >= nearest.0 {
                i += if next < 0 { -next as usize } else { 1 };
                continue;
            }
            i += 1;
            if next < 0 {
                continue;
            }
            let node = &self.nodes[next as usize];
            let node_ref = node.node_ref;
            if !filter.passes(self, node_ref) {
                continue;
            }

            // A polygon only replaces the nearest one when it is strictly nearer, so skipping nodes doesn't change the
            // result.
            let poly = node.poly as usize;
            let (position, distance) = if bounds_distance == 0.0 && tile.contains(poly, center) {
                let height = tile.height(poly, center);
                let above_climb = ((center[1] - height).abs() - tile.walkable_climb).max(0.0);
                ([center[0], height, center[2]], above_climb * above_climb)
            } else {
                let position = tile.closest_on_outline(poly, center);
                (position, distance_sqr(position, center))
            };
            if distance < nearest.0 {
                *nearest = (distance, Some(NearestPoly { node_ref, position }));
            }
        }
    }

    /// Finds the polygons whose bounds overlap a box.
    pub fn query_polygons<F: QueryFilter>(&self, bounds: &Box3, filter: &F) -> Vec<NodeRef> {
        let mut result = Vec::with_capacity(32);
        self.query_polygons_into(bounds, filter, &mut result);
        result
    }

    /// Like [`NavMesh::query_polygons`], replacing the contents of `out`.
    pub fn query_polygons_into<F: QueryFilter>(&self, bounds: &Box3, filter: &F, out: &mut Vec<NodeRef>) {
        out.clear();
        for tile in self.tiles_in([bounds[0], bounds[2]], [bounds[3], bounds[5]]) {
            let query = quantize(tile, bounds);
            let tree = &tile.bv_tree.nodes[..];
            let mut i = 0;
            while let Some(bv_node) = tree.get(i) {
                let index = bv_node.index;
                // Branches instead of a conditional step: the next node then doesn't wait for this comparison.
                if !bv_node.overlaps(&query) {
                    if index < 0 {
                        i += -index as usize;
                        continue;
                    }
                } else if index >= 0 {
                    let node_ref = self.nodes[index as usize].node_ref;
                    if filter.passes(self, node_ref) {
                        out.push(node_ref);
                    }
                }
                i += 1;
            }
        }
    }

    /// The closest point on a polygon, including its height detail. `None` when the reference isn't to a polygon.
    #[inline]
    pub fn closest_point_on_poly(&self, node_ref: NodeRef, point: Vec3) -> Option<ClosestPoint> {
        let (tile, poly) = self.poly(node_ref)?;
        let (position, is_over_poly) = tile.closest_point(poly, point);
        Some(ClosestPoint { position, is_over_poly })
    }

    /// The point itself with the height of the polygon when it is over the polygon, and otherwise the closest point on
    /// the polygon edges. Unlike [`NavMesh::closest_point_on_poly`] this ignores the height detail of the edges.
    #[inline]
    pub fn closest_point_on_poly_boundary(&self, node_ref: NodeRef, point: Vec3) -> Option<Vec3> {
        let (tile, poly) = self.poly(node_ref)?;
        if !is_finite(point) {
            return None;
        }
        if tile.contains(poly, point) {
            return Some([point[0], tile.height(poly, point), point[2]]);
        }
        let corners = tile.corners(poly);
        let first = corners.first()?;
        let mut min = f64::MAX;
        let mut nearest = (first, first);
        let mut closest = 0.0;
        for (i, a) in corners.iter().enumerate() {
            let b = &corners[if i + 1 == corners.len() { 0 } else { i + 1 }];
            let (distance, t) = distance_pt_seg_sqr_2d(point, *a, *b);
            if distance < min {
                min = distance;
                nearest = (a, b);
                closest = t;
            }
        }
        Some(lerp(*nearest.0, *nearest.1, closest))
    }

    /// The height of a polygon at a point. `None` when the point isn't over the polygon.
    #[inline]
    pub fn poly_height(&self, node_ref: NodeRef, point: Vec3) -> Option<f64> {
        let (tile, poly) = self.poly(node_ref)?;
        tile.contains(poly, point).then(|| tile.height(poly, point))
    }

    /// The end points of the portal between two connected nodes. For off-mesh connections, both are the end point of the
    /// connection.
    #[inline]
    pub fn portal_points(&self, from: NodeRef, to: NodeRef) -> Option<(Vec3, Vec3)> {
        let (link, portal) = self.link_with_portal(from, to)?;
        if from.is_poly() && to.is_poly() {
            self.poly(from)?;
            Some((portal.left, portal.right))
        } else {
            Some((link.mid_point, link.mid_point))
        }
    }
}
