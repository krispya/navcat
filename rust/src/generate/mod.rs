//! Nav mesh generation: triangles are rasterized to a voxel heightfield, partitioned into regions,
//! and traced back into polygons.

mod common;
mod compact_heightfield;
mod context;
mod contours;
mod filters;
mod heightfield;
mod input_mesh;
mod planar;
mod poly_mesh;
mod poly_mesh_detail;
mod poly_neighbours;
mod rasterize_shapes;
mod regions;
mod tile_polys;
mod workspace;

pub use common::*;
pub use compact_heightfield::*;
pub use context::*;
pub use contours::*;
pub use filters::*;
pub use heightfield::*;
pub use input_mesh::*;
pub use poly_mesh::*;
pub use poly_mesh_detail::*;
pub use poly_neighbours::*;
pub use rasterize_shapes::*;
pub use regions::*;
pub use tile_polys::*;
pub use workspace::Workspace;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildError {
    /// The heightfield needs more regions than fit in a region id. Use smaller tiles.
    RegionIdOverflow,
}

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::RegionIdOverflow => f.write_str("too many regions for the region id type, use smaller tiles"),
        }
    }
}

impl std::error::Error for BuildError {}
