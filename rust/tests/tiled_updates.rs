//! The same local edits as koota/tests/tiled-updates.test.ts.
use navcat::blocks::{
    NavMeshOptions, generate_tiled_nav_mesh, update_tiled_nav_mesh, update_tiled_nav_mesh_with_workspaces,
};
use navcat::generate::BuildContext;
use navcat::query::{NavMesh, NodeRef};

const OPTIONS: NavMeshOptions = NavMeshOptions {
    cell_size: 0.25,
    cell_height: 0.15,
    walkable_radius: 0.25,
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

/// Seven tiles, each made of eight strips. Leave a hole by omitting strips first..end.
fn floor(first: u32, end: u32) -> (Vec<f64>, Vec<u32>) {
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for i in 0..56 {
        if (first..end).contains(&i) {
            continue;
        }
        let x = f64::from(i) / 2.0;
        let v = (positions.len() / 3) as u32;
        positions.extend([x, 0.0, 0.0, x, 0.0, 4.0, x + 0.5, 0.0, 4.0, x + 0.5, 0.0, 0.0]);
        indices.extend([v, v + 1, v + 2, v, v + 2, v + 3]);
    }
    (positions, indices)
}

fn first_node(mesh: &NavMesh, x: i32) -> NodeRef {
    mesh.tile_node(mesh.tile_at(x, 0, 0).unwrap(), 0).node_ref
}

/// The same polygons can have different indices and sequences after an edit. Compare links by tile and polygon.
fn check_full(mesh: &NavMesh, positions: &[f64], indices: &[u32], options: &NavMeshOptions) {
    let full = generate_tiled_nav_mesh(&mut BuildContext::new(), positions, indices, options, 16, 1).unwrap();
    let edges = |mesh: &NavMesh, node| {
        let mut edges = Vec::new();
        for link in &mesh.node(node).unwrap().links {
            assert!(mesh.is_valid(link.to));
            let (tile, poly) = mesh.poly(link.to).unwrap();
            edges.push((tile.x, tile.y, tile.layer, poly, link.edge, link.side, link.bmin, link.bmax));
        }
        edges.sort_unstable();
        edges
    };
    assert_eq!(mesh.tiles().count(), full.tiles().count());
    for tile in mesh.tiles() {
        let expected = full.tile_at(tile.x, tile.y, tile.layer).unwrap();
        assert_eq!(tile.bounds, expected.bounds);
        assert_eq!(tile.poly_count(), expected.poly_count());
        for p in 0..tile.poly_count() {
            assert_eq!(tile.corners(p), expected.corners(p));
            assert_eq!(tile.detail_points(p), expected.detail_points(p));
            assert_eq!(tile.detail_triangles(p), expected.detail_triangles(p));
            assert_eq!(tile.neis(p), expected.neis(p));
            assert_eq!(tile.flags(p), expected.flags(p));
            assert_eq!(tile.area(p), expected.area(p));
            assert_eq!(
                edges(mesh, mesh.tile_node(tile, p).node_ref),
                edges(&full, full.tile_node(expected, p).node_ref)
            );
        }
    }
}

#[test]
fn local_edits_include_borders_preserve_distant_polygons_and_empty_and_restore_tiles() {
    for threads in [1, 3] {
        let ctx = &mut BuildContext::new();
        let mut workspaces = Vec::new();
        let mut mesh = NavMesh::new([0.0; 3], 0.0, 0.0);
        let mut build = |mesh: &mut NavMesh, (positions, indices): (Vec<f64>, Vec<u32>), changed| {
            update_tiled_nav_mesh_with_workspaces(
                ctx,
                &mut workspaces,
                mesh,
                &positions,
                &indices,
                &OPTIONS,
                16,
                threads,
                changed,
            )
            .unwrap();
            check_full(mesh, &positions, &indices, &OPTIONS);
        };
        let bounds = [12.0, 0.0, 0.0, 16.0, 0.0, 4.0];
        build(&mut mesh, floor(0, 0), bounds);
        let distant = first_node(&mesh, 0);
        let neighbour = first_node(&mesh, 2);
        build(&mut mesh, floor(25, 26), [12.5, 0.0, 0.0, 13.0, 0.0, 4.0]);
        assert!(!mesh.is_valid(neighbour));
        for _ in 0..2 {
            let removed = first_node(&mesh, 3);
            build(&mut mesh, floor(24, 32), bounds);
            assert!(!mesh.is_valid(removed));
            assert_eq!(mesh.tiles().count(), 6);
            build(&mut mesh, floor(0, 0), bounds);
            assert_eq!(mesh.tiles().count(), 7);
            assert!(mesh.is_valid(distant));
        }
    }
}

#[test]
fn outside_edits_leave_the_grid_alone_and_incompatible_settings_or_bounds_rebuild_it() {
    let mut mesh = NavMesh::new([0.0; 3], 0.0, 0.0);
    let build = |mesh: &mut NavMesh, (positions, indices): (Vec<f64>, Vec<u32>), options: &NavMeshOptions| {
        update_tiled_nav_mesh(
            &mut BuildContext::new(),
            mesh,
            &positions,
            &indices,
            options,
            16,
            1,
            [40.0, 0.0, 40.0, 41.0, 0.0, 41.0],
        )
        .unwrap();
        check_full(mesh, &positions, &indices, options);
    };
    build(&mut mesh, floor(0, 0), &OPTIONS);
    let first = first_node(&mesh, 0);
    build(&mut mesh, floor(0, 0), &OPTIONS);
    assert_eq!(first_node(&mesh, 0), first);
    let options = NavMeshOptions { walkable_radius: 0.5, ..OPTIONS };
    build(&mut mesh, floor(0, 0), &options);
    assert!(!mesh.is_valid(first));
    build(&mut mesh, floor(0, 8), &options);
    let before_empty = first_node(&mesh, 0);
    build(&mut mesh, floor(0, 56), &options);
    assert_eq!(mesh.tiles().count(), 0);
    build(&mut mesh, floor(0, 0), &options);
    assert!(!mesh.is_valid(before_empty));
}
