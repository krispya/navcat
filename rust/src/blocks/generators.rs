use std::sync::atomic::{AtomicUsize, Ordering};

use super::chunky_tri_mesh::ChunkyTriMesh;
use crate::generate::*;
use crate::math::Box3;
use crate::query::{NavMesh, Tile, TileParams};

const TRIANGLES_PER_CHUNK: usize = 256;

/// Options for [`generate_solo_nav_mesh`] and [`generate_tiled_nav_mesh`]. Distances are in world units, unless noted
/// otherwise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavMeshOptions {
    /// The size of a voxel on the xz plane. Smaller is more precise and slower. A third to half of the agent radius is a
    /// good start.
    pub cell_size: f64,
    /// The height of a voxel.
    pub cell_height: f64,
    /// The radius of the agent: how far the nav mesh stays away from walls.
    pub walkable_radius: f64,
    /// How high a step the agent can climb.
    pub walkable_climb: f64,
    /// How much space the agent needs above the floor.
    pub walkable_height: f64,
    /// The steepest slope the agent can walk on, in degrees.
    pub walkable_slope_angle: f64,
    /// Regions with fewer voxels than this are left out, when they aren't connected to others.
    pub min_region_area: usize,
    /// Regions with fewer voxels than this are merged with others where possible.
    pub merge_region_area: usize,
    /// How far simplified outlines can be from the original, in voxels.
    pub max_simplification_error: f64,
    /// The longest edge along the outside of the nav mesh, in voxels. 0 for no limit.
    pub max_edge_length: f64,
    pub max_vertices_per_poly: usize,
    /// The distance between height samples. 0 to only sample the edges of polygons.
    pub detail_sample_distance: f64,
    /// How far the height of the surface can be from the voxels.
    pub detail_sample_max_error: f64,
}

impl NavMeshOptions {
    fn walkable_radius_voxels(&self) -> i32 {
        (self.walkable_radius / self.cell_size).ceil() as i32
    }

    fn walkable_climb_voxels(&self) -> i32 {
        (self.walkable_climb / self.cell_height).ceil() as i32
    }

    fn walkable_height_voxels(&self) -> i32 {
        (self.walkable_height / self.cell_height).ceil() as i32
    }

    /// Turns a heightfield into a tile, and returns its memory. `None` when there is no space to walk.
    fn build_tile(
        &self,
        ctx: &mut BuildContext,
        heightfield: Heightfield,
        border_size: usize,
        position: [i32; 2],
    ) -> (Result<Option<Tile>, BuildError>, Workspace) {
        let (climb, height) = (self.walkable_climb_voxels(), self.walkable_height_voxels());
        let mut columns = heightfield.into_columns();
        filter_low_hanging_walkable_obstacles(&mut columns, climb);
        filter_ledge_spans(&mut columns, height, climb);
        filter_walkable_low_height_spans(&mut columns, height);

        let mut compact = build_compact_heightfield(ctx, height, climb, columns);
        let tile = self.build_tile_from_compact(ctx, &mut compact, border_size, position);
        (tile, compact.into_workspace())
    }

    fn build_tile_from_compact(
        &self,
        ctx: &mut BuildContext,
        compact: &mut CompactHeightfield,
        border_size: usize,
        [x, y]: [i32; 2],
    ) -> Result<Option<Tile>, BuildError> {
        erode_walkable_area(self.walkable_radius_voxels(), compact);
        build_distance_field(compact);
        build_regions(ctx, compact, border_size, self.min_region_area, self.merge_region_area)?;

        let tessellation = ContourTessellation { wall_edges: true, area_edges: false };
        let contours = build_contours(ctx, compact, self.max_simplification_error, self.max_edge_length, tessellation);
        let mut mesh = build_poly_mesh(ctx, &contours, self.max_vertices_per_poly);
        if mesh.poly_count() == 0 {
            return Ok(None);
        }
        for (area, flags) in mesh.areas.iter_mut().zip(&mut mesh.flags) {
            if *area == WALKABLE_AREA {
                *area = 0;
            }
            if *area == 0 {
                *flags = 1;
            }
        }
        let detail =
            build_poly_mesh_detail(ctx, &mesh, compact, self.detail_sample_distance, self.detail_sample_max_error);

        let polys = poly_mesh_to_tile_polys(&mesh);
        let detail = poly_mesh_detail_to_tile_detail_mesh(&polys, detail);
        Ok(Some(Tile::new(TileParams {
            x,
            y,
            layer: 0,
            bounds: mesh.bounds,
            polys,
            detail,
            cell_size: self.cell_size,
            cell_height: self.cell_height,
            walkable_height: self.walkable_height,
            walkable_radius: self.walkable_radius,
            walkable_climb: self.walkable_climb,
        })))
    }
}

/// Generates a nav mesh with a single tile. Fine for small scenes.
///
/// `positions` has 3 numbers per vertex, and `indices` has 3 vertices per triangle.
pub fn generate_solo_nav_mesh<T: Copy + Into<f64>>(
    ctx: &mut BuildContext,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
) -> Result<NavMesh, BuildError> {
    generate_solo_nav_mesh_with_workspace(ctx, &mut Workspace::new(), positions, indices, options)
}

/// Like [`generate_solo_nav_mesh`], in the memory of `workspace`. With the same workspace for every nav mesh, only the
/// first ones allocate the memory that the heightfields need.
pub fn generate_solo_nav_mesh_with_workspace<T: Copy + Into<f64>>(
    ctx: &mut BuildContext,
    workspace: &mut Workspace,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
) -> Result<NavMesh, BuildError> {
    if indices.is_empty() {
        return Ok(NavMesh::new([0.0; 3], 0.0, 0.0));
    }
    let bounds = calculate_mesh_bounds(positions, indices);
    let (width, height) = calculate_grid_size(&bounds, options.cell_size);
    let memory = std::mem::take(workspace);
    let mut heightfield =
        Heightfield::with_workspace(memory, width, height, bounds, options.cell_size, options.cell_height);

    let mut areas = vec![NULL_AREA; indices.len() / 3];
    mark_walkable_triangles(positions, indices, &mut areas, options.walkable_slope_angle);
    rasterize_triangles(ctx, &mut heightfield, positions, indices, &areas, options.walkable_climb_voxels());

    let (tile, memory) = options.build_tile(ctx, heightfield, 0, [0, 0]);
    *workspace = memory;
    let tile = tile?;
    let b = tile.as_ref().map_or(bounds, |tile| tile.bounds);
    let mut nav_mesh = NavMesh::new([b[0], b[1], b[2]], b[3] - b[0], b[5] - b[2]);
    if let Some(tile) = tile {
        nav_mesh.add_tile(tile);
    }
    Ok(nav_mesh)
}

/// Generates a nav mesh with tiles of `tile_size` by `tile_size` voxels. This is the better choice for large scenes, and
/// for scenes that change.
///
/// Tiles are built on `threads` threads, or on one for every CPU core with 0. The result is always the same.
pub fn generate_tiled_nav_mesh<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
) -> Result<NavMesh, BuildError> {
    generate_tiles(ctx, None, positions, indices, options, tile_size, threads, None)
}

/// Like [`generate_tiled_nav_mesh`], in the memory of `workspaces`: every thread builds all of its tiles in one of them.
/// Workspaces are added when there are fewer than threads. With the same list for every nav mesh, only the first ones
/// allocate the memory that the heightfields need.
pub fn generate_tiled_nav_mesh_with_workspaces<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    workspaces: &mut Vec<Workspace>,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
) -> Result<NavMesh, BuildError> {
    generate_tiles(ctx, Some(workspaces), positions, indices, options, tile_size, threads, None)
}

/// Rebuilds tiles whose padded bounds touch `changed` on the xz plane. Supply all the current geometry and
/// the union of the old and new bounds of the changed triangles. A different grid, scene bounds or options
/// causes a full rebuild. Discard references to replaced tiles and their nodes.
pub fn update_tiled_nav_mesh<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    nav_mesh: &mut NavMesh,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
    changed: Box3,
) -> Result<(), BuildError> {
    update_tiles(ctx, None, nav_mesh, positions, indices, options, tile_size, threads, changed)
}

/// Like [`update_tiled_nav_mesh`], reusing the same scratch memory as [`generate_tiled_nav_mesh_with_workspaces`].
pub fn update_tiled_nav_mesh_with_workspaces<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    workspaces: &mut Vec<Workspace>,
    nav_mesh: &mut NavMesh,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
    changed: Box3,
) -> Result<(), BuildError> {
    update_tiles(ctx, Some(workspaces), nav_mesh, positions, indices, options, tile_size, threads, changed)
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TiledBuild {
    bounds: Box3,
    options: NavMeshOptions,
    tile_size: usize,
}

fn update_tiles<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    workspaces: Option<&mut Vec<Workspace>>,
    nav_mesh: &mut NavMesh,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
    changed: Box3,
) -> Result<(), BuildError> {
    let tile_size = tile_size.max(1);
    if !indices.is_empty() {
        let build = TiledBuild { bounds: calculate_mesh_bounds(positions, indices), options: *options, tile_size };
        if nav_mesh.tiled_build.as_deref() == Some(&build) {
            return build_tiles(ctx, workspaces, nav_mesh, positions, indices, &build, threads, Some(changed));
        }
    }
    *nav_mesh = generate_tiles(ctx, workspaces, positions, indices, options, tile_size, threads, Some(nav_mesh))?;
    Ok(())
}

/// Without `workspaces`, every tile gets new memory.
fn generate_tiles<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    workspaces: Option<&mut Vec<Workspace>>,
    positions: &[T],
    indices: &[u32],
    options: &NavMeshOptions,
    tile_size: usize,
    threads: usize,
    previous: Option<&NavMesh>,
) -> Result<NavMesh, BuildError> {
    let tile_size = tile_size.max(1);
    let world_size = tile_size as f64 * options.cell_size;
    let bounds = if indices.is_empty() { [0.0; 6] } else { calculate_mesh_bounds(positions, indices) };
    let mut nav_mesh = NavMesh::new([bounds[0], bounds[1], bounds[2]], world_size, world_size);
    if let Some(previous) = previous {
        nav_mesh.continue_sequences(previous);
    }
    if indices.is_empty() {
        return Ok(nav_mesh);
    }
    let build = TiledBuild { bounds, options: *options, tile_size };
    build_tiles(ctx, workspaces, &mut nav_mesh, positions, indices, &build, threads, None)?;
    nav_mesh.tiled_build = Some(Box::new(build));
    Ok(nav_mesh)
}

fn build_tiles<T: Copy + Into<f64> + Sync>(
    ctx: &mut BuildContext,
    mut workspaces: Option<&mut Vec<Workspace>>,
    nav_mesh: &mut NavMesh,
    positions: &[T],
    indices: &[u32],
    build: &TiledBuild,
    threads: usize,
    changed: Option<Box3>,
) -> Result<(), BuildError> {
    let TiledBuild { bounds, ref options, tile_size } = *build;
    let (width, height) = calculate_grid_size(&bounds, options.cell_size);
    let size = tile_size as f64 * options.cell_size;
    let border_size = options.walkable_radius_voxels().max(0) as usize + 3;
    let border = border_size as f64 * options.cell_size;
    // Compare the same padded coordinates as rasterization, including exact contact at a seam.
    let range = |axis: usize, cells: usize| {
        let mut range = 0..cells.div_ceil(tile_size);
        if let Some(changed) = changed {
            while !range.is_empty() && bounds[axis] + (range.start + 1) as f64 * size + border < changed[axis] {
                range.start += 1;
            }
            while !range.is_empty() && bounds[axis] + (range.end - 1) as f64 * size - border > changed[axis + 3] {
                range.end -= 1;
            }
        }
        range
    };
    let (columns, rows) = (range(0, width), range(2, height));
    let count = columns.len() * rows.len();
    if count == 0 {
        return Ok(());
    }
    let position = |i: usize| [(columns.start + i / rows.len()) as i32, (rows.start + i % rows.len()) as i32];

    // Which triangles can be walked on is found out once, for all tiles.
    let triangles = ChunkyTriMesh::new(positions, indices, TRIANGLES_PER_CHUNK);
    let mut areas = vec![NULL_AREA; triangles.triangles().len()];
    mark_walkable_triangles(positions, triangles.triangles().as_flattened(), &mut areas, options.walkable_slope_angle);
    let input = TiledInput { positions, triangles, areas, bounds, options, tile_size, border_size };
    // The memory of a thread, which is only kept when the caller wants it back.
    let build = |ctx: &mut BuildContext, memory: &mut Option<Workspace>, i: usize| match memory {
        Some(workspace) => input.build(ctx, workspace, position(i)),
        None => input.build(ctx, &mut Workspace::new(), position(i)),
    };

    let threads = match threads {
        0 => std::thread::available_parallelism().map_or(1, |n| n.get()),
        n => n,
    };
    let threads = threads.min(count);
    let mut memory: Vec<Option<Workspace>> = match &mut workspaces {
        Some(workspaces) => (0..threads).map(|_| Some(workspaces.pop().unwrap_or_default())).collect(),
        None => vec![None; threads],
    };
    let mut keep = |memory: Vec<Option<Workspace>>| {
        if let Some(workspaces) = &mut workspaces {
            workspaces.extend(memory.into_iter().flatten());
        }
    };
    // Finish building every replacement before changing the live mesh. A failed build leaves it usable.
    let sequence = nav_mesh.next_tile_sequence;
    let mut pending = Vec::new();
    let mut accept = |i, tile| {
        if changed.is_some() {
            pending.push((i, tile));
        } else if let Some(tile) = tile {
            nav_mesh.insert_tile(tile, sequence);
        }
    };
    if threads == 1 {
        for i in 0..count {
            match build(ctx, &mut memory[0], i) {
                Ok(tile) => accept(i, tile),
                Err(error) => {
                    keep(memory);
                    return Err(error);
                }
            }
        }
        keep(memory);
    } else {
        let next = AtomicUsize::new(0);
        let work = |mut memory: Option<Workspace>| {
            let mut built = Vec::new();
            loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= count {
                    return (built, memory);
                }
                let mut ctx = BuildContext::new();
                let tile = build(&mut ctx, &mut memory, i);
                built.push((i, tile, ctx));
            }
        };
        let (mut built, memory) = std::thread::scope(|scope| {
            let mut memory = memory.into_iter();
            let own = memory.next().flatten();
            let workers: Vec<_> = memory.map(|memory| scope.spawn(|| work(memory))).collect();
            let (mut built, own) = work(own);
            let mut memory = vec![own];
            for worker in workers {
                let (tiles, used) = worker.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic));
                built.extend(tiles);
                memory.push(used);
            }
            (built, memory)
        });
        keep(memory);
        built.sort_unstable_by_key(|&(i, ..)| i);
        for (i, tile, tile_ctx) in built {
            ctx.logs.extend(tile_ctx.logs);
            ctx.times.extend(tile_ctx.times);
            accept(i, tile?);
        }
    }
    for (i, tile) in pending {
        if let Some(tile) = tile {
            nav_mesh.insert_tile(tile, sequence);
        } else {
            let [x, y] = position(i);
            nav_mesh.remove_tile(x, y, 0);
        }
    }
    Ok(())
}

struct TiledInput<'a, T> {
    positions: &'a [T],
    triangles: ChunkyTriMesh,
    /// of every triangle, in the order of the chunks
    areas: Vec<u8>,
    bounds: Box3,
    options: &'a NavMeshOptions,
    tile_size: usize,
    border_size: usize,
}

impl<T: Copy + Into<f64>> TiledInput<'_, T> {
    /// Builds a tile in the memory of `workspace`.
    fn build(
        &self,
        ctx: &mut BuildContext,
        workspace: &mut Workspace,
        [x, y]: [i32; 2],
    ) -> Result<Option<Tile>, BuildError> {
        let Self { positions, options, bounds: b, .. } = self;
        let size = self.tile_size as f64 * options.cell_size;
        let border = self.border_size as f64 * options.cell_size;
        let bounds = [
            b[0] + x as f64 * size - border,
            b[1],
            b[2] + y as f64 * size - border,
            b[0] + (x + 1) as f64 * size + border,
            b[4],
            b[2] + (y + 1) as f64 * size + border,
        ];
        let cells = self.tile_size + self.border_size * 2;
        let memory = std::mem::take(workspace);
        let mut heightfield =
            Heightfield::with_workspace(memory, cells, cells, bounds, options.cell_size, options.cell_height);

        let climb = options.walkable_climb_voxels();
        for chunk in self.triangles.chunk_ranges_in_rect([bounds[0], bounds[2]], [bounds[3], bounds[5]]) {
            let indices = self.triangles.triangles()[chunk.clone()].as_flattened();
            rasterize_triangles(ctx, &mut heightfield, positions, indices, &self.areas[chunk], climb);
        }
        let (tile, memory) = options.build_tile(ctx, heightfield, self.border_size, [x, y]);
        *workspace = memory;
        tile
    }
}
