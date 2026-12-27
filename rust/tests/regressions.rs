//! Bugs that were found in the TypeScript library during the port, for cases that the parity test doesn't reach. The
//! TypeScript tests for the same bugs are in `tst/`.

use std::cell::Cell;
use std::collections::HashSet;

use navcat::blocks::{
    AgentParams, Crowd, NavMeshOptions, generate_solo_nav_mesh, generate_solo_nav_mesh_with_workspace,
    generate_tiled_nav_mesh, generate_tiled_nav_mesh_with_workspaces,
};
use navcat::generate::*;
use navcat::math::{Vec3, distance};
use navcat::query::*;

const SIZE: usize = 12;
const HALF_EXTENTS: Vec3 = [0.5; 3];
const START: Vec3 = [1.3, 0.0, 1.4];
const END: Vec3 = [2.2, 0.0, 10.6];

/// A flat grid of `size` by `size` quads of 1 m.
fn grid_polys(size: usize, is_hole: impl Fn(usize, usize) -> bool) -> TilePolys {
    let mut polys = TilePolys::default();
    let row = size as u32 + 1;
    for z in 0..=size {
        polys.vertices.extend((0..=size).map(|x| [x as f64, 0.0, z as f64]));
    }
    for z in 0..size {
        for x in 0..size {
            if !is_hole(x, z) {
                let v = z as u32 * row + x as u32;
                polys.push(&[v, v + row, v + row + 1, v + 1], 0, 1);
            }
        }
    }
    let size = size as f64;
    polygons_to_tile_polys(polys, false, &[0.0, 0.0, 0.0, size, 1.0, size])
}

fn grid_nav_mesh(is_hole: impl Fn(usize, usize) -> bool) -> NavMesh {
    let polys = grid_polys(SIZE, is_hole);
    let size = SIZE as f64;
    let mut nav_mesh = NavMesh::new([0.0; 3], size, size);
    nav_mesh.add_tile(Tile::new(TileParams {
        x: 0,
        y: 0,
        layer: 0,
        bounds: [0.0, 0.0, 0.0, size, 1.0, size],
        detail: polys_to_tile_detail_mesh(&polys),
        polys,
        cell_size: 0.1,
        cell_height: 0.1,
        walkable_height: 1.0,
        walkable_radius: 0.1,
        walkable_climb: 0.5,
    }));
    nav_mesh
}

/// A wall across the middle, with a gap at one end.
fn is_wall(x: usize, z: usize) -> bool {
    z == 6 && x < 10
}

fn nearest(nav_mesh: &NavMesh, position: Vec3) -> NodeRef {
    nav_mesh.find_nearest_poly(position, HALF_EXTENTS, &AnyQueryFilter).expect("a polygon").node_ref
}

fn is_connected(nav_mesh: &NavMesh, path: &[NodeRef]) -> bool {
    let links = |node_ref| &nav_mesh.node(node_ref).expect("a node").links;
    path.windows(2).all(|pair| links(pair[0]).iter().any(|link| link.to == pair[1]))
}

/// Stacked floors of parallel walkways, one cell wide with one cell between them.
fn build_walkways(size: usize, floors: u16) -> CompactHeightfield {
    let bounds = [0.0, 0.0, 0.0, size as f64, 100.0, size as f64];
    let mut heightfield = Heightfield::new(size, size, bounds, 1.0, 1.0);
    for z in 0..size {
        for x in (0..size).step_by(2) {
            for floor in 0..floors {
                heightfield.add_span(x, z, floor * 20, floor * 20 + 2, WALKABLE_AREA, 1);
            }
        }
    }
    build_compact_heightfield(&mut BuildContext::new(), 5, 1, heightfield.into_columns())
}

#[test]
fn regions_with_more_runs_in_a_row_than_cells() {
    // Span 0 stands for a missing neighbour.
    let count = |chf: &CompactHeightfield| chf.regions[1..].iter().collect::<HashSet<_>>().len();
    let ctx = &mut BuildContext::new();
    let mut chf = build_walkways(16, 4);
    build_regions_monotone(ctx, &mut chf, 0, 0, 0).expect("regions");
    assert_eq!(count(&chf), 8 * 4);

    let mut chf = build_walkways(16, 4);
    build_layer_regions(ctx, &mut chf, 0, 0).expect("regions");
    assert_eq!(count(&chf), 8 * 4);
}

#[test]
fn polys_in_large_tiles_are_linked_to_their_neighbours() {
    // More polygons than fit in 15 bits.
    let size = 190;
    let polys = grid_polys(size, |_, _| false);
    assert!(polys.polys.len() > 0x8000);
    for z in 0..size {
        for x in 0..size {
            let i = x + z * size;
            // Polygons are counted from 1, 0 is an edge without a neighbour.
            let expected = [
                if x > 0 { i } else { 0 },
                if z < size - 1 { i + size + 1 } else { 0 },
                if x < size - 1 { i + 2 } else { 0 },
                if z > 0 { i + 1 - size } else { 0 },
            ];
            assert_eq!(polys.neis[polys.polys[i].range()], expected.map(|nei| nei as u32));
        }
    }
}

#[test]
fn any_angle_paths_are_complete_and_connected() {
    let nav_mesh = &grid_nav_mesh(is_wall);
    let path = NavMeshQuery::new().find_path(nav_mesh, START, END, HALF_EXTENTS, &AnyQueryFilter, 5.0).expect("a path");
    assert!(path.complete && is_connected(nav_mesh, &path.nodes));
    assert!(distance(path.points.last().expect("an end").position, END) < 1e-6);

    let mut query = SlicedNodePathQuery::new(AnyQueryFilter);
    query.start(nav_mesh, nearest(nav_mesh, START), nearest(nav_mesh, END), START, END, true);
    while query.status() == SlicedStatus::InProgress {
        query.update(nav_mesh, 10);
    }
    let path = query.finish(nav_mesh).expect("a path");
    assert!(path.complete && is_connected(nav_mesh, &path.nodes));
}

#[test]
fn cost_gets_a_valid_previous_node_or_none() {
    struct Filter(Cell<usize>);
    impl QueryFilter for Filter {
        fn cost(
            &self,
            nav_mesh: &NavMesh,
            from: Vec3,
            to: Vec3,
            previous: Option<NodeRef>,
            _: NodeRef,
            _: Option<NodeRef>,
        ) -> f64 {
            self.0.set(self.0.get() + 1);
            let area = previous.map_or(0, |previous| nav_mesh.node(previous).expect("a node").area);
            distance(from, to) * (1.0 + area as f64)
        }
    }
    let nav_mesh = &grid_nav_mesh(is_wall);
    let (start, end) = (nearest(nav_mesh, START), nearest(nav_mesh, END));
    for raycast_distance in [0.0, 5.0] {
        let filter = Filter(Cell::new(0));
        let path = NavMeshQuery::new().find_node_path(nav_mesh, start, end, START, END, &filter, raycast_distance);
        assert!(path.expect("a path").complete && filter.0.get() > 0);
    }
}

#[test]
fn smooth_path_starting_exactly_on_an_off_mesh_connection_takes_it() {
    // The wall has no gap: the connection is the only way across.
    let mut nav_mesh = grid_nav_mesh(|_, z| z == 6);
    nav_mesh.add_off_mesh_connection(OffMeshConnection {
        start: START,
        end: [2.5, 0.0, 8.5],
        radius: 0.5,
        bidirectional: false,
        flags: 1,
        area: 0,
    });
    let options = SmoothPathOptions { step_size: 0.5, slop: 0.01, max_points: 256, raycast_distance: 0.0 };
    let path = NavMeshQuery::new().find_smooth_path(&nav_mesh, START, END, HALF_EXTENTS, &AnyQueryFilter, options);
    assert!(distance(path.expect("a path").points.last().expect("an end").position, END) < 1e-6);
}

#[test]
fn straight_path_along_disconnected_nodes_has_at_most_max_points() {
    let nav_mesh = &grid_nav_mesh(is_wall);
    let (start, end) = (nearest(nav_mesh, START), nearest(nav_mesh, END));
    let path = NavMeshQuery::new().find_node_path(nav_mesh, start, end, START, END, &AnyQueryFilter, 0.0);
    let mut nodes = path.expect("a path").nodes;
    nodes.remove(nodes.len() - 3);
    assert!(!is_connected(nav_mesh, &nodes));

    let find = |max_points| {
        let options = StraightPathOptions { max_points, crossings: Crossings::All };
        nav_mesh.find_straight_path(START, END, &nodes, options).expect("a path")
    };
    let all = find(None);
    assert!(all.partial && !all.max_points_reached);
    for max_points in 1..all.points.len() {
        let path = find(Some(max_points));
        assert_eq!(path.points.len(), max_points);
        assert!(path.max_points_reached);
    }
}

#[test]
fn agent_stays_at_its_target_after_arriving() {
    let nav_mesh = grid_nav_mesh(|_, _| false);
    let mut crowd = Crowd::new(0.6);
    let id = crowd.add_agent(&nav_mesh, START, AgentParams::default(), AnyQueryFilter);
    crowd.request_move_target(id, nearest(&nav_mesh, END), END);
    let mut has_arrived = false;
    for _ in 0..600 {
        crowd.update(&nav_mesh, 1.0 / 60.0);
        let is_at_target = crowd.agent(id).expect("an agent").is_at_target(0.3);
        assert!(is_at_target || !has_arrived);
        has_arrived |= is_at_target;
    }
    assert!(has_arrived);
}

/// A floor of `size` by `size` m with `steps` platforms on it, each higher than the one before.
fn stepped_floor(size: f64, steps: usize) -> (Vec<f64>, Vec<u32>) {
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    let mut quad = |min: [f64; 2], max: [f64; 2], y: f64| {
        let first = (positions.len() / 3) as u32;
        positions.extend([min[0], y, min[1], min[0], y, max[1], max[0], y, max[1], max[0], y, min[1]]);
        indices.extend([first, first + 1, first + 2, first, first + 2, first + 3]);
    };
    quad([0.0, 0.0], [size, size], 0.0);
    for step in 0..steps {
        let start = size * (step as f64 + 0.3) / steps as f64;
        quad([start, size * 0.2], [start + size * 0.4 / steps as f64, size * 0.7], 0.3 * (step + 1) as f64);
    }
    (positions, indices)
}

#[test]
fn builds_in_used_memory_give_the_same_nav_mesh() {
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
    let tiles = |nav_mesh: Result<NavMesh, BuildError>| {
        format!("{:?}", nav_mesh.expect("a nav mesh").tiles().collect::<Vec<_>>())
    };
    let ctx = &mut BuildContext::new();
    let mut workspace = Workspace::new();
    let mut workspaces = Vec::new();
    // Larger and smaller ones in turn, so that the memory has more in it than a build needs.
    for (size, steps) in [(12.0, 3), (5.0, 1), (9.0, 4), (12.0, 2), (3.0, 0)] {
        let (positions, indices) = stepped_floor(size, steps);
        let expected = tiles(generate_solo_nav_mesh(ctx, &positions, &indices, &options));
        assert!(expected.len() > 1000);
        let solo = generate_solo_nav_mesh_with_workspace(ctx, &mut workspace, &positions, &indices, &options);
        assert_eq!(tiles(solo), expected);

        for threads in [1, 3] {
            let expected = tiles(generate_tiled_nav_mesh(ctx, &positions, &indices, &options, 24, threads));
            let tiled = generate_tiled_nav_mesh_with_workspaces(
                ctx,
                &mut workspaces,
                &positions,
                &indices,
                &options,
                24,
                threads,
            );
            assert_eq!(tiles(tiled), expected);
        }
        assert_eq!(workspaces.len(), 3);
    }
}
