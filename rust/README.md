# navcat for Rust

A Rust port of [navcat](../README.md): navigation mesh generation, path queries and crowds, without dependencies.

Results are **bit-identical** to the TypeScript library. Both use `f64` and evaluate in the same order, and the tests compare digests of every value in 421 sections of 17 scenarios.

## Usage

```rust
use navcat::blocks::{NavMeshOptions, generate_solo_nav_mesh};
use navcat::generate::BuildContext;
use navcat::query::{DefaultQueryFilter, NavMeshQuery};

// Two triangles, 10 by 10 m.
let positions = [0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 10.0, 0.0, 10.0, 10.0, 0.0, 0.0];
let indices = [0, 1, 2, 0, 2, 3];
let options = NavMeshOptions {
    cell_size: 0.15,
    cell_height: 0.15,
    walkable_radius: 0.3,
    walkable_climb: 0.5,
    walkable_height: 1.8,
    walkable_slope_angle: 45.0,
    min_region_area: 8,
    merge_region_area: 20,
    max_simplification_error: 1.3,
    max_edge_length: 12.0,
    max_vertices_per_poly: 5,
    detail_sample_distance: 0.9,
    detail_sample_max_error: 0.15,
};
let nav_mesh = generate_solo_nav_mesh(&mut BuildContext::default(), &positions, &indices, &options).unwrap();

// A query keeps its memory, so use the same one for many paths.
let mut query = NavMeshQuery::new();
let half_extents = [1.0, 1.0, 1.0];
let filter = DefaultQueryFilter::default();
let path = query.find_path(&nav_mesh, [1.0, 0.0, 1.0], [9.0, 0.0, 9.0], half_extents, &filter, 0.0).unwrap();
assert_eq!(path.points.len(), 2);
```

- `generate` turns triangles into the polygons of a nav mesh tile, step by step.
- `query` holds the nav mesh, and finds paths and positions on it.
- `blocks` combines the steps for common cases: solo and tiled nav meshes, crowds and flood fill. Tiles can be generated on several threads.

A build works in a `Workspace`: the memory of its heightfields and of the steps that work on them. `Heightfield::new` and the generators above allocate one for every build. To build many nav meshes or tiles without allocating that memory again, keep the workspace:

```rust
use navcat::generate::{Heightfield, Workspace, build_compact_heightfield};

let mut workspace = Workspace::new();
for _ in 0..2 {
    let bounds = [0.0, 0.0, 0.0, 10.0, 5.0, 10.0];
    let heightfield = Heightfield::with_workspace(workspace, 64, 64, bounds, 0.15, 0.15);
    // Rasterize, filter the columns, and build the rest from the compact heightfield.
    let compact = build_compact_heightfield(&mut Default::default(), 12, 4, heightfield.into_columns());
    workspace = compact.into_workspace();
}
```

`generate_solo_nav_mesh_with_workspace` and `generate_tiled_nav_mesh_with_workspaces` do the same for whole nav meshes.

### Updating a tiled nav mesh

After `generate_tiled_nav_mesh`, call `update_tiled_nav_mesh` with the existing mesh, the complete current geometry and a world-space box covering both the old and new bounds of the changed triangles. For repeated edits, `update_tiled_nav_mesh_with_workspaces` also accepts the workspaces from the initial build.

```rust
# use navcat::blocks::{NavMeshOptions, update_tiled_nav_mesh_with_workspaces};
# use navcat::generate::{BuildContext, BuildError, Workspace};
# use navcat::query::NavMesh;
# fn edit(ctx: &mut BuildContext, workspaces: &mut Vec<Workspace>, mesh: &mut NavMesh,
#     positions: &[f32], indices: &[u32], options: &NavMeshOptions,
#     [min_x, min_y, min_z, max_x, max_y, max_z]: [f64; 6]) -> Result<(), BuildError> {
let tile_size = 64;
let threads = 1;
update_tiled_nav_mesh_with_workspaces(
    ctx, workspaces, mesh, positions, indices, options, tile_size, threads,
    [min_x, min_y, min_z, max_x, max_y, max_z],
)?;
# Ok(())
# }
```

The generator rebuilds the triangle index and replaces tiles whose padded bounds touch the box on the xz plane. Empty tiles are removed. References to polygons in untouched tiles remain valid. Refresh paths that crossed a replaced tile. A different scene extent, tile size or build setting requires a full rebuild, which the update performs automatically. See [the edit tests](tests/tiled_updates.rs).

Queries that return a list have a variant that ends in `_into`, like `find_path_into`, `find_node_path_into`, `find_straight_path_into`, `find_smooth_path_into`, `move_along_surface_into`, `find_local_neighbourhood_into`, `query_polygons_into`, `raycast_into` and `wall_segments_into`, and `finish_into` for sliced searches. It writes to a result of the caller that can be used again, so that the lists of a result aren't allocated for every query. The benchmarks use these.

A `SlicedNodePathQuery` makes space for visiting every node of the nav mesh, so that a search never has to while it is going on. Keep one and use it for many searches. A `Crowd` shares a few searches between its agents: an agent takes one when it is its turn to look for a long path, and gives it back when the path is found.

Not ported: the debug drawing in `src/debug.ts`, the three.js helpers, and the debug data of obstacle avoidance.

## Tests

```sh
cd rust
cargo test --release
```

`tests/parity.rs` runs the scenarios and compares them with `tests/parity/golden.txt`, which is recorded from the TypeScript library. After changing behaviour on purpose, record it again from the root of the repository:

```sh
TSX_TSCONFIG_PATH=bench/tsconfig.json bench/node_modules/.bin/tsx rust/tests/parity/record.ts
```

When a digest differs, set `PARITY_DUMP` to a folder in both runs to write the raw values and compare them.

## Benchmarks

```sh
node rust/benches/run.mjs [filter] [--json results.json] [--repeat times] [--quick] [--wasm]
```

`--wasm` also runs the Rust benchmarks as WebAssembly in V8, which needs `rustup target add wasm32-wasip1`. It takes 1.3–1.4x as long as native, see [the Koota port](../koota/README.md#rust-as-webassembly).

With `NAVCAT_REUSE=1`, the Rust side keeps one workspace for all builds of a benchmark instead of allocating a new one for each. The names of the benchmarks are the same.

`node koota/bench/run.mjs edit/world` compares full and incremental builds in Koota and Rust. It raises a box by 0.9 m and puts it back, checking the link counts after both edits. Times are per edit. These benchmarks always reuse one workspace on one thread. The original TypeScript generator supplies the full rebuild baseline only.

See the [timings for edits and watershed region building](../koota/README.md#editing-a-tiled-mesh).
