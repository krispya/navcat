use super::common::{MESH_NULL_IDX, POLY_NEIS_FLAG_EXT_LINK};
use super::tile_polys::TilePolys;
use crate::math::Vec3;

/// The xz bounds that portal edges lie on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PortalBounds {
    pub min_x: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_z: f64,
}

/// Fills in the neighbour of every polygon edge: the index of the neighbouring polygon plus one, 0 for a wall, or
/// [`POLY_NEIS_FLAG_EXT_LINK`] and the side of the tile for edges on `portals`.
pub fn build_poly_neighbours(polys: &mut TilePolys, portals: Option<PortalBounds>) {
    polys.neis.clear();
    polys.neis.resize(polys.indices.len(), 0);

    connect_polys(polys);
    if let Some(bounds) = portals {
        mark_portals(polys, &bounds);
    }
}

struct Edge {
    /// the higher vertex, the lower one is where the list of edges starts
    v1: u32,
    next: u32,
    /// where the edge is in `TilePolys::neis`
    slot: u32,
    poly: u32,
    matched: bool,
}

/// Connects every pair of polygons that share an edge, walked in opposite directions.
fn connect_polys(polys: &mut TilePolys) {
    let TilePolys { vertices, polys, indices, neis } = polys;
    let mut first_edge = vec![MESH_NULL_IDX; vertices.len()];
    let mut edges: Vec<Edge> = Vec::with_capacity(indices.len() / 2 + 1);

    for (poly_index, poly) in polys.iter().enumerate() {
        let corners = &indices[poly.range()];
        for (j, &v0) in corners.iter().enumerate() {
            let v1 = corners[if j + 1 == corners.len() { 0 } else { j + 1 }];
            if v0 < v1 {
                let first = &mut first_edge[v0 as usize];
                let edge =
                    Edge { v1, next: *first, slot: poly.first + j as u32, poly: poly_index as u32, matched: false };
                *first = edges.len() as u32;
                edges.push(edge);
            }
        }
    }

    for (poly_index, poly) in polys.iter().enumerate() {
        let poly_index = poly_index as u32;
        let corners = &indices[poly.range()];
        for (j, &v0) in corners.iter().enumerate() {
            let v1 = corners[if j + 1 == corners.len() { 0 } else { j + 1 }];
            if v0 <= v1 {
                continue;
            }
            let mut e = first_edge[v1 as usize];
            while let Some(edge) = edges.get_mut(e as usize) {
                if edge.v1 == v0 && !edge.matched {
                    // An edge that leads back to the same polygon stays unmatched.
                    if edge.poly != poly_index {
                        edge.matched = true;
                        neis[edge.slot as usize] = poly_index + 1;
                        neis[poly.first as usize + j] = edge.poly + 1;
                    }
                    break;
                }
                e = edge.next;
            }
        }
    }
}

fn mark_portals(polys: &mut TilePolys, bounds: &PortalBounds) {
    let TilePolys { vertices, polys, indices, neis } = polys;
    for poly in polys.iter() {
        let corners = &indices[poly.range()];
        for (j, nei) in neis[poly.range()].iter_mut().enumerate() {
            if *nei != 0 {
                continue;
            }
            let a: Vec3 = vertices[corners[j] as usize];
            let b: Vec3 = vertices[corners[if j + 1 == corners.len() { 0 } else { j + 1 }] as usize];
            let side = if a[0] == bounds.min_x && b[0] == bounds.min_x {
                4
            } else if a[2] == bounds.max_z && b[2] == bounds.max_z {
                2
            } else if a[0] == bounds.max_x && b[0] == bounds.max_x {
                0
            } else if a[2] == bounds.min_z && b[2] == bounds.min_z {
                6
            } else {
                continue;
            };
            *nei = POLY_NEIS_FLAG_EXT_LINK | side;
        }
    }
}
