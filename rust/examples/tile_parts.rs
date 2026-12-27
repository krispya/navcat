//! What "build and add tile" consists of, to compare with `koota/bench/_tile2.ts`.
#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::time::Instant;

use common::{create_boxes, load_nav_test};
use navcat::generate::*;
use navcat::query::*;

fn median(mut f: impl FnMut() -> f64) -> f64 {
    let mut times = Vec::new();
    let start = Instant::now();
    while times.len() < 20 || start.elapsed().as_secs_f64() < 1.5 {
        times.push(f());
    }
    times.sort_by(f64::total_cmp);
    times[times.len() / 2]
}

fn main() {
    for (name, scene) in [("world", create_boxes(42, 300, 50.0)), ("nav-test", load_nav_test())] {
        let (positions, indices) = (&scene.positions, &scene.indices);
        let ctx = &mut BuildContext::new();
        let bounds = calculate_mesh_bounds(positions, indices);
        let (w, h) = calculate_grid_size(&bounds, 0.15);
        let mut areas = vec![NULL_AREA; indices.len() / 3];
        mark_walkable_triangles(positions, indices, &mut areas, 45.0);
        let mut hf = Heightfield::new(w, h, bounds, 0.15, 0.15);
        rasterize_triangles(ctx, &mut hf, positions, indices, &areas, 4);
        let mut columns = hf.into_columns();
        filter_low_hanging_walkable_obstacles(&mut columns, 4);
        filter_ledge_spans(&mut columns, 2, 4);
        filter_walkable_low_height_spans(&mut columns, 2);
        let mut chf = build_compact_heightfield(ctx, 2, 4, columns);
        erode_walkable_area(1, &mut chf);
        build_distance_field(&mut chf);
        build_regions(ctx, &mut chf, 0, 8, 20).expect("regions");
        let tessellation = ContourTessellation { wall_edges: true, area_edges: false };
        let contours = build_contours(ctx, &mut chf, 1.3, 12.0, tessellation);
        let mesh = build_poly_mesh(ctx, &contours, 5);
        let detail = build_poly_mesh_detail(ctx, &mesh, &chf, 0.9, 0.15);

        let polys = poly_mesh_to_tile_polys(&mesh);
        let tile_detail = poly_mesh_detail_to_tile_detail_mesh(&polys, detail.clone());
        let count = polys.polys.len() as f64;
        let params = TileParams {
            x: 0,
            y: 0,
            layer: 0,
            bounds: mesh.bounds,
            polys: polys.clone(),
            detail: tile_detail.clone(),
            cell_size: 0.15,
            cell_height: 0.15,
            walkable_height: 0.25,
            walkable_radius: 0.1,
            walkable_climb: 0.5,
        };
        let tile = Tile::new(params.clone());
        let report =
            |part: &str, ns: f64| println!("{part:8} {name:8} {:8.1} us {:5.0} ns per polygon", ns / 1e3, ns / count);
        report(
            "polys",
            median(|| {
                let detail = detail.clone();
                let start = Instant::now();
                let polys = poly_mesh_to_tile_polys(&mesh);
                black_box(poly_mesh_detail_to_tile_detail_mesh(&polys, detail));
                start.elapsed().as_nanos() as f64
            }),
        );
        report(
            "create",
            median(|| {
                let params = params.clone();
                let start = Instant::now();
                black_box(Tile::new(params));
                start.elapsed().as_nanos() as f64
            }),
        );
        // The part of creating a tile that sorts its polygons into a tree of bounding volumes.
        report(
            "bv tree",
            median(|| {
                let start = Instant::now();
                black_box(tile.build_bv_tree());
                start.elapsed().as_nanos() as f64
            }),
        );
        report(
            "add",
            median(|| {
                let tile = tile.clone();
                let mut nav_mesh = NavMesh::new([0.0; 3], 50.0, 50.0);
                let start = Instant::now();
                nav_mesh.add_tile(tile);
                let ns = start.elapsed().as_nanos() as f64;
                black_box(nav_mesh);
                ns
            }),
        );
        report(
            "drop",
            median(|| {
                let mut nav_mesh = NavMesh::new([0.0; 3], 50.0, 50.0);
                nav_mesh.add_tile(tile.clone());
                let start = Instant::now();
                drop(nav_mesh);
                start.elapsed().as_nanos() as f64
            }),
        );
    }
}
