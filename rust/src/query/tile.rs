use std::ops::Range;

use super::bv_tree::{BV_LIMIT, BvTree};
use super::node::NodeRef;
use crate::generate::{
    DETAIL_EDGE_BOUNDARY, POLY_NEIS_FLAG_EXT_LINK, POLY_NEIS_FLAG_EXT_LINK_DIR_MASK, TileDetailMesh, TilePolys,
};
use crate::geometry::{distance_pt_seg_sqr_2d, point_in_poly, tri_area_2d};
use crate::math::{Box3, Vec3, lerp};

/// Everything needed to build a [`Tile`].
#[derive(Clone, Debug)]
pub struct TileParams {
    /// the position of the tile in the grid of tiles, along the x axis
    pub x: i32,
    /// the position of the tile in the grid of tiles, along the z axis
    pub y: i32,
    /// tiles at the same position need different layers
    pub layer: i32,
    pub bounds: Box3,
    pub polys: TilePolys,
    pub detail: TileDetailMesh,
    /// The size of a voxel. For tiles that weren't made from voxels, use the precision required along x and z.
    pub cell_size: f64,
    pub cell_height: f64,
    /// the agent height in world units
    pub walkable_height: f64,
    /// the agent radius in world units
    pub walkable_radius: f64,
    /// the highest ledge an agent can step on, in world units
    pub walkable_climb: f64,
}

/// Where the data of a polygon is in the arrays of its tile.
#[derive(Clone, Copy, Debug)]
struct PolyData {
    points: u32,
    /// the polygon has this many vertices, the points after that belong to the detail mesh
    corners: u32,
    points_end: u32,
    neis: u32,
    /// the detail triangles, and their faces
    triangles: u32,
    triangles_end: u32,
    edges: u32,
    edges_end: u32,
    area: u8,
    flags: u32,
    /// twice the area of the polygon on the xz plane
    surface: f64,
}

/// The geometry of a detail triangle, for finding the height at a position.
#[derive(Clone, Copy, Debug)]
struct Face {
    corner: Vec3,
    /// The way to the second and to the third corner. Their x and z are negated when that makes the area positive.
    to_second: Vec3,
    to_third: Vec3,
    /// twice the area on the xz plane, or -1 for a triangle without one
    area: f64,
}

impl Face {
    fn new(a: Vec3, b: Vec3, c: Vec3) -> Self {
        let (abx, abz) = (b[0] - a[0], b[2] - a[2]);
        let (acx, acz) = (c[0] - a[0], c[2] - a[2]);
        let area = acx * abz - acz * abx;
        let sign = if area < 0.0 { -1.0 } else { 1.0 };
        Self {
            corner: a,
            to_second: [abx * sign, b[1] - a[1], abz * sign],
            to_third: [acx * sign, c[1] - a[1], acz * sign],
            area: if area.abs() < 1e-6 { -1.0 } else { area * sign },
        }
    }
}

/// A detail triangle edge on the outline of its polygon, for finding the closest position.
#[derive(Clone, Copy, Debug)]
struct OutlineEdge {
    start: Vec3,
    /// from the start to the end
    way: Vec3,
    /// the squared length on the xz plane
    length_sqr: f64,
}

impl OutlineEdge {
    fn new(a: Vec3, b: Vec3) -> Self {
        let (x, z) = (b[0] - a[0], b[2] - a[2]);
        Self { start: a, way: [x, b[1] - a[1], z], length_sqr: x * x + z * z }
    }
}

/// A polygon edge on the side of the tile, with what is needed to connect it to the edges of other tiles.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PortalEdge {
    pub poly: u32,
    pub edge: u8,
    pub side: u8,
    /// the start and the end of the edge
    pub a: Vec3,
    pub b: Vec3,
    /// the position across the side of the tile
    pub across: f64,
    pub slab: Slab,
}

impl PortalEdge {
    /// Along the side of a tile, positions vary in z on the x sides and in x on the z sides.
    #[inline(always)]
    pub fn axis(side: u8) -> usize {
        if side.is_multiple_of(4) { 2 } else { 0 }
    }

    fn new(poly: u32, edge: u8, side: u8, a: Vec3, b: Vec3) -> Self {
        let axis = Self::axis(side);
        Self { poly, edge, side, a, b, across: a[2 - axis], slab: Slab::new(a, b, axis) }
    }
}

/// An edge on the side of a tile, as positions along the side and heights, from low to high positions.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slab {
    pub min: [f64; 2],
    pub max: [f64; 2],
}

impl Slab {
    fn new(a: Vec3, b: Vec3, axis: usize) -> Self {
        let (a, b) = ([a[axis], a[1]], [b[axis], b[1]]);
        if a[0] < b[0] { Self { min: a, max: b } } else { Self { min: b, max: a } }
    }

    /// Whether two edges overlap for more than twice `pad`, at heights no more than twice `climb` apart.
    pub fn overlaps(&self, other: &Self, pad: f64, climb: f64) -> bool {
        let min_x = (self.min[0] + pad).max(other.min[0] + pad);
        let max_x = (self.max[0] - pad).min(other.max[0] - pad);
        if min_x > max_x {
            return false;
        }

        let line = |s: &Self| {
            let d = (s.max[1] - s.min[1]) / (s.max[0] - s.min[0]);
            let k = s.min[1] - d * s.min[0];
            (d * min_x + k, d * max_x + k)
        };
        let (a_min, a_max) = line(self);
        let (b_min, b_max) = line(other);
        let d_min = b_min - a_min;
        let d_max = b_max - a_max;
        if d_min * d_max < 0.0 {
            return true;
        }
        let threshold = climb * 2.0 * (climb * 2.0);
        d_min * d_min <= threshold || d_max * d_max <= threshold
    }
}

/// [`Tile::neighbours`] for an edge without a neighbour in the tile.
pub(crate) const NEI_WALL: NodeRef = NodeRef::INVALID;
/// [`Tile::neighbours`] for an edge that can have neighbours in other tiles.
pub(crate) const NEI_EXTERNAL: NodeRef = NodeRef::from_bits(u64::MAX - 1);

/// A part of a nav mesh that can be added and removed on its own.
#[derive(Clone, Debug)]
pub struct Tile {
    pub(crate) id: u32,
    pub(crate) sequence: u32,
    pub x: i32,
    pub y: i32,
    pub layer: i32,
    pub bounds: Box3,
    pub cell_size: f64,
    pub cell_height: f64,
    pub walkable_height: f64,
    pub walkable_radius: f64,
    pub walkable_climb: f64,

    polys: Vec<PolyData>,
    /// For each polygon its vertices, followed by the extra vertices of its detail mesh. Every polygon has a copy of
    /// its own, so that a query reads the points of a polygon from one place.
    points: Vec<Vec3>,
    neis: Vec<u32>,
    /// detail triangles, indexing the points of the polygon
    triangles: Vec<[u8; 4]>,
    /// the geometry of each detail triangle
    faces: Vec<Face>,
    /// the detail triangle edges on the outline of each polygon
    edges: Vec<OutlineEdge>,
    pub(crate) portal_edges: Vec<PortalEdge>,
    pub(crate) bv_tree: BvTree,
    /// the node of each polygon, while the tile is part of a nav mesh
    pub(crate) nodes: Vec<u32>,
    /// What is across every polygon edge, while the tile is part of a nav mesh: a node of the tile, [`NEI_WALL`] or
    /// [`NEI_EXTERNAL`]. In the order of `neis`.
    neighbours: Vec<NodeRef>,
}

/// The bounds of every polygon with its detail, in the units of the bounding volume tree.
fn poly_bounds<'a>(
    polys: &'a [PolyData],
    points: &'a [Vec3],
    bounds: Box3,
    quant_factor: f64,
) -> impl Iterator<Item = Box3> + 'a {
    polys.iter().map(move |poly| {
        let Some((first, rest)) = points[poly.points as usize..poly.points_end as usize].split_first() else {
            return [0.0; 6];
        };
        let mut b = [first[0], first[1], first[2], first[0], first[1], first[2]];
        for p in rest {
            for axis in 0..3 {
                b[axis] = b[axis].min(p[axis]);
                b[axis + 3] = b[axis + 3].max(p[axis]);
            }
        }
        std::array::from_fn(|i| (b[i] - bounds[i % 3]) * quant_factor)
    })
}

impl Tile {
    /// # Panics
    /// Panics when there isn't one detail mesh per polygon, when an index is out of range, or when a polygon has more
    /// than 256 vertices.
    pub fn new(params: TileParams) -> Self {
        let TileParams { polys: source, detail, bounds, .. } = params;
        assert_eq!(source.polys.len(), detail.meshes.len(), "every polygon needs a detail mesh");
        assert_eq!(source.neis.len(), source.indices.len(), "the poly neighbours are missing");

        let mut polys = Vec::with_capacity(source.polys.len());
        let mut points = Vec::with_capacity(source.indices.len() + detail.vertices.len());
        let mut triangles = Vec::with_capacity(detail.triangles.len());
        let mut faces = Vec::with_capacity(detail.triangles.len());
        let mut edges = Vec::with_capacity(source.indices.len());
        let mut portal_edges = Vec::new();

        for (index, (poly, mesh)) in source.polys.iter().zip(&detail.meshes).enumerate() {
            let first_point = points.len();
            let first_triangle = triangles.len();
            let first_edge = edges.len();
            points.extend(source.indices[poly.range()].iter().map(|&v| source.vertices[v as usize]));
            points.extend_from_slice(&detail.vertices[range(mesh.vertices_base, mesh.vertices_count)]);
            triangles.extend_from_slice(&detail.triangles[range(mesh.triangles_base, mesh.triangles_count)]);

            let point_count = points.len() - first_point;
            assert!(poly.count <= 256, "a polygon can have at most 256 vertices");
            let poly_points = &points[first_point..];
            for triangle in &triangles[first_triangle..] {
                assert!(triangle[..3].iter().all(|&v| (v as usize) < point_count), "detail vertex out of range");
                let corner = |i: usize| poly_points[triangle[i] as usize];
                faces.push(Face::new(corner(0), corner(1), corner(2)));
                for (from, to) in EDGES {
                    if edge_flags(triangle, from) & DETAIL_EDGE_BOUNDARY != 0 {
                        edges.push(OutlineEdge::new(corner(from), corner(to)));
                    }
                }
            }

            let corners = &poly_points[..poly.count as usize];
            let mut surface = 0.0;
            for i in 2..corners.len() {
                surface += tri_area_2d(corners[0], corners[i - 1], corners[i]);
            }

            for (edge, nei) in source.neis[poly.range()].iter().enumerate() {
                if nei & POLY_NEIS_FLAG_EXT_LINK != 0 {
                    let side = (nei & POLY_NEIS_FLAG_EXT_LINK_DIR_MASK) as u8;
                    let (a, b) = (corners[edge], corners[if edge + 1 == corners.len() { 0 } else { edge + 1 }]);
                    portal_edges.push(PortalEdge::new(index as u32, edge as u8, side, a, b));
                }
            }

            polys.push(PolyData {
                points: first_point as u32,
                corners: poly.count,
                points_end: points.len() as u32,
                neis: poly.first,
                triangles: first_triangle as u32,
                triangles_end: triangles.len() as u32,
                edges: first_edge as u32,
                edges_end: edges.len() as u32,
                area: poly.area,
                flags: poly.flags,
                surface,
            });
        }

        // Usually the units of the bounding volumes are cells.
        let size = (bounds[3] - bounds[0]).max(bounds[4] - bounds[1]).max(bounds[5] - bounds[2]);
        let quant_factor = (1.0 / params.cell_size).min((BV_LIMIT - 2) as f64 / size);
        let bv_tree = BvTree::new(poly_bounds(&polys, &points, bounds, quant_factor), quant_factor);

        Self {
            id: u32::MAX,
            sequence: u32::MAX,
            x: params.x,
            y: params.y,
            layer: params.layer,
            bounds,
            cell_size: params.cell_size,
            cell_height: params.cell_height,
            walkable_height: params.walkable_height,
            walkable_radius: params.walkable_radius,
            walkable_climb: params.walkable_climb,
            polys,
            points,
            neis: source.neis,
            triangles,
            faces,
            edges,
            portal_edges,
            bv_tree,
            nodes: Vec::new(),
            neighbours: Vec::new(),
        }
    }

    /// Builds the bounding volume tree of the polygons again, like [`Tile::new`] does, and returns how many nodes it
    /// has. Only for measuring how long that takes.
    #[doc(hidden)]
    pub fn build_bv_tree(&self) -> usize {
        let quant_factor = self.bv_tree.quant_factor;
        BvTree::new(poly_bounds(&self.polys, &self.points, self.bounds, quant_factor), quant_factor).nodes.len()
    }

    /// Points the edges of the polygons and the bounding volume tree to the nodes of the polygons, after these got
    /// their nodes. `node_ref` returns the reference of a node.
    pub(crate) fn resolve_nodes(&mut self, node_ref: impl Fn(u32) -> NodeRef) {
        self.bv_tree.set_nodes(&self.nodes);
        let Self { neis, nodes, neighbours, .. } = self;
        neighbours.clear();
        neighbours.extend(neis.iter().map(|&nei| {
            if nei != 0 && nei as usize <= nodes.len() {
                node_ref(nodes[nei as usize - 1])
            } else if nei & POLY_NEIS_FLAG_EXT_LINK != 0 {
                NEI_EXTERNAL
            } else {
                NEI_WALL
            }
        }));
    }

    /// Forgets the nodes of the polygons, when the tile is removed from its nav mesh.
    pub(crate) fn take_nodes(&mut self) -> Vec<u32> {
        self.neighbours.clear();
        std::mem::take(&mut self.nodes)
    }

    #[inline]
    pub fn poly_count(&self) -> usize {
        self.polys.len()
    }

    /// The vertices of a polygon.
    #[inline(always)]
    pub fn corners(&self, poly: usize) -> &[Vec3] {
        let p = &self.polys[poly];
        &self.points[p.points as usize..(p.points + p.corners) as usize]
    }

    /// The vertices of a polygon, followed by the extra vertices of its detail mesh.
    #[inline(always)]
    pub fn detail_points(&self, poly: usize) -> &[Vec3] {
        let p = &self.polys[poly];
        &self.points[p.points as usize..p.points_end as usize]
    }

    /// The detail triangles of a polygon: three indices into [`Tile::detail_points`], and the edge flags.
    #[inline(always)]
    pub fn detail_triangles(&self, poly: usize) -> &[[u8; 4]] {
        let p = &self.polys[poly];
        &self.triangles[p.triangles as usize..p.triangles_end as usize]
    }

    /// What is across each edge of a polygon, see [`build_poly_neighbours`](crate::generate::build_poly_neighbours).
    #[inline(always)]
    pub fn neis(&self, poly: usize) -> &[u32] {
        let p = &self.polys[poly];
        &self.neis[p.neis as usize..(p.neis + p.corners) as usize]
    }

    /// The node across each edge of a polygon, [`NEI_WALL`] or [`NEI_EXTERNAL`].
    #[inline(always)]
    pub(crate) fn neighbours(&self, poly: usize) -> &[NodeRef] {
        let p = &self.polys[poly];
        &self.neighbours[p.neis as usize..(p.neis + p.corners) as usize]
    }

    /// The area a polygon was built with. A node of the nav mesh can be given a different one.
    pub fn area(&self, poly: usize) -> u8 {
        self.polys[poly].area
    }

    /// The flags a polygon was built with. A node of the nav mesh can be given different ones.
    pub fn flags(&self, poly: usize) -> u32 {
        self.polys[poly].flags
    }

    /// The start and end of a polygon edge.
    #[inline(always)]
    pub(crate) fn edge(&self, poly: usize, edge: usize) -> (Vec3, Vec3) {
        let corners = self.corners(poly);
        (corners[edge], corners[if edge + 1 == corners.len() { 0 } else { edge + 1 }])
    }

    #[inline(always)]
    pub(crate) fn contains(&self, poly: usize, point: Vec3) -> bool {
        point_in_poly(point, self.corners(poly))
    }

    /// Twice the area of a polygon on the xz plane.
    #[inline(always)]
    pub(crate) fn surface(&self, poly: usize) -> f64 {
        self.polys[poly].surface
    }

    /// The surface height at a point that is inside the polygon in the xz plane.
    #[inline]
    pub(crate) fn height(&self, poly: usize, point: Vec3) -> f64 {
        let p = &self.polys[poly];
        let [x, _, z] = point;
        for face in &self.faces[p.triangles as usize..p.triangles_end as usize] {
            let px = x - face.corner[0];
            let pz = z - face.corner[2];
            let u = face.to_second[2] * px - face.to_second[0] * pz;
            let v = face.to_third[0] * pz - face.to_third[2] * px;
            // Which triangle it is in is hard to predict, so this doesn't short-circuit.
            if (u >= 0.0) & (v >= 0.0) & (u + v <= face.area) {
                return face.corner[1] + (face.to_third[1] * u + face.to_second[1] * v) / face.area;
            }
        }
        self.height_on_edges(poly, point)
    }

    /// The height for a point on an edge that is just outside of every triangle because of rounding.
    #[cold]
    fn height_on_edges(&self, poly: usize, point: Vec3) -> f64 {
        let points = self.detail_points(poly);
        let mut min = f64::MAX;
        let mut closest = ([0.0; 3], [0.0; 3], 0.0);
        for t in self.detail_triangles(poly) {
            for (from, to) in EDGES {
                // Inner edges are shared by two triangles, look at them once.
                if edge_flags(t, from) & DETAIL_EDGE_BOUNDARY == 0 && t[from] < t[to] {
                    continue;
                }
                let (a, b) = (points[t[from] as usize], points[t[to] as usize]);
                let (distance, s) = distance_pt_seg_sqr_2d(point, a, b);
                if distance < min {
                    min = distance;
                    closest = (a, b, s);
                }
            }
        }
        lerp(closest.0, closest.1, closest.2)[1]
    }

    /// The point on the outline of the polygon closest to `point` in the xz plane.
    #[inline]
    pub(crate) fn closest_on_outline(&self, poly: usize, point: Vec3) -> Vec3 {
        let p = &self.polys[poly];
        let [x, _, z] = point;
        let mut min = f64::MAX;
        let mut nearest = None;
        let mut closest = 0.0;
        for edge in &self.edges[p.edges as usize..p.edges_end as usize] {
            let (ax, az) = (edge.start[0], edge.start[2]);
            let (abx, abz) = (edge.way[0], edge.way[2]);
            let mut t = abx * (x - ax) + abz * (z - az);
            if edge.length_sqr > 0.0 {
                t /= edge.length_sqr;
            }
            let t = t.clamp(0.0, 1.0);
            let dx = ax + t * abx - x;
            let dz = az + t * abz - z;
            let distance = dx * dx + dz * dz;
            if distance < min {
                min = distance;
                nearest = Some(edge);
                closest = t;
            }
        }
        let Some(OutlineEdge { start, way, .. }) = nearest else { return [0.0; 3] };
        [start[0] + closest * way[0], start[1] + closest * way[1], start[2] + closest * way[2]]
    }

    /// The point on the polygon closest to `point`, and whether `point` is above or below the polygon.
    #[inline]
    pub(crate) fn closest_point(&self, poly: usize, point: Vec3) -> (Vec3, bool) {
        if self.contains(poly, point) {
            ([point[0], self.height(poly, point), point[2]], true)
        } else {
            (self.closest_on_outline(poly, point), false)
        }
    }
}

/// The edges of a triangle in the order they are checked.
const EDGES: [(usize, usize); 3] = [(2, 0), (0, 1), (1, 2)];

#[inline(always)]
fn edge_flags(triangle: &[u8; 4], edge: usize) -> u8 {
    (triangle[3] >> (edge * 2)) & 0x3
}

fn range(base: u32, count: u32) -> Range<usize> {
    base as usize..(base + count) as usize
}
