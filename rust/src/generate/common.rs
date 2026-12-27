/// Offsets to the 4 neighbouring cells: -x, +z, +x, -z.
pub const DIR_OFFSETS: [[i32; 2]; 4] = [[-1, 0], [0, 1], [1, 0], [0, -1]];

pub const NULL_AREA: u8 = 0;
pub const WALKABLE_AREA: u8 = 1;

/// Set on region ids that belong to the tile border.
pub const BORDER_REG: u16 = 0x8000;
/// Marks a contour vertex that lies on the tile border.
pub const BORDER_VERTEX: u32 = 0x10000;
/// Marks a contour edge between two areas.
pub const AREA_BORDER: u32 = 0x20000;
/// Extracts the region id from a contour vertex.
pub const CONTOUR_REG_MASK: u32 = 0xffff;
pub const MULTIPLE_REGS: u16 = 0;

/// Marks an unused vertex slot of a poly mesh polygon, or an edge without a neighbour.
pub const MESH_NULL_IDX: u32 = u32::MAX;

pub const MAX_HEIGHT: i32 = 0xffff;
/// How many layers a compact heightfield column can address through a connection.
pub const MAX_LAYERS: u32 = 0x3f - 1;

/// Set on a polygon edge that is a portal to another tile.
pub const POLY_NEIS_FLAG_EXT_LINK: u32 = 0x4000_0000;
/// Extracts the side from an external edge.
pub const POLY_NEIS_FLAG_EXT_LINK_DIR_MASK: u32 = 0xff;
