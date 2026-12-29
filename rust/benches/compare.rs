//! The Rust side of the benchmarks, see run.mjs. compare.ts does the same.

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::time::{Duration, Instant};

use common::{Random, Scene, create_boxes, load_nav_test};
use navcat::blocks::*;
use navcat::generate::*;
use navcat::math::Vec3;
use navcat::query::*;

struct Bench {
    only: String,
    quick: bool,
    warmup: Duration,
    measure: Duration,
    /// Samples run for at least this long.
    sample: Duration,
    /// Whether builds use the memory of the build before them, instead of allocating their own. Set with
    /// `NAVCAT_REUSE=1`.
    reuse: bool,
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

fn print(name: &str, ns: f64, check: f64) {
    println!("{{\"name\":\"{name}\",\"ns\":{ns},\"check\":\"{:x}\"}}", check.to_bits());
}

impl Bench {
    /// `run` does `count` operations and returns a checksum.
    fn run(&self, name: &str, count: usize, mut run: impl FnMut() -> f64) {
        if !name.contains(&self.only) {
            return;
        }
        let check = run();
        let mut runs = 0;
        let start = Instant::now();
        while runs < if self.quick { 1 } else { 3 } || start.elapsed() < self.warmup {
            black_box(run());
            runs += 1;
        }
        let per_sample = (self.sample.as_secs_f64() / (start.elapsed().as_secs_f64() / runs as f64)).ceil() as usize;
        let mut samples = Vec::new();
        let start = Instant::now();
        while samples.len() < if self.quick { 1 } else { 5 } || start.elapsed() < self.measure {
            let sample_start = Instant::now();
            for _ in 0..per_sample {
                black_box(run());
            }
            samples.push(sample_start.elapsed().as_nanos() as f64 / (per_sample * count) as f64);
        }
        print(name, median(&mut samples), check);
    }

    fn includes(&self, prefix: &str) -> bool {
        prefix.starts_with(&self.only) || self.only.starts_with(prefix)
    }
}

const OPTIONS: NavMeshOptions = NavMeshOptions {
    cell_size: 0.15,
    cell_height: 0.15,
    walkable_radius: 0.1,
    walkable_climb: 0.5,
    walkable_height: 0.25,
    walkable_slope_angle: 45.0,
    min_region_area: 8,
    merge_region_area: 20,
    max_simplification_error: 1.3,
    max_edge_length: 12.0,
    max_vertices_per_poly: 5,
    detail_sample_distance: 0.9,
    detail_sample_max_error: 0.15,
};
const TILE_SIZE: usize = 64;

fn time<R>(times: &mut Vec<(&'static str, f64)>, step: &'static str, f: impl FnOnce() -> R) -> R {
    let start = Instant::now();
    let result = f();
    times.push((step, start.elapsed().as_nanos() as f64));
    result
}

/// Times every step of generating a nav mesh.
fn bench_steps(bench: &Bench, scene: &str, Scene { positions, indices }: &Scene) {
    let name = format!("generate/{scene}/step/");
    if !bench.includes(&name) {
        return;
    }
    let o = &OPTIONS;
    let mut steps: Vec<(&'static str, Vec<f64>)> = Vec::new();
    let mut check = 0.0;
    let mut runs = 0;
    // The memory of the last build, when builds reuse it.
    let mut workspace = Workspace::new();
    let start = Instant::now();
    while runs < if bench.quick { 4 } else { 8 } || start.elapsed() < (bench.warmup + bench.measure) * 3 {
        if runs == 3 || (runs > 3 && start.elapsed() < bench.warmup) {
            steps.clear();
        }
        runs += 1;
        let ctx = &mut BuildContext::new();
        let times = &mut Vec::new();
        let bounds = calculate_mesh_bounds(positions, indices);
        let (w, h) = calculate_grid_size(&bounds, o.cell_size);
        let mut areas = vec![NULL_AREA; indices.len() / 3];
        time(times, "mark walkable triangles", || mark_walkable_triangles(positions, indices, &mut areas, 45.0));
        let memory = if bench.reuse { std::mem::take(&mut workspace) } else { Workspace::new() };
        let hf = time(times, "rasterize triangles", || {
            let mut hf = Heightfield::with_workspace(memory, w, h, bounds, o.cell_size, o.cell_height);
            rasterize_triangles(ctx, &mut hf, positions, indices, &areas, 4);
            hf
        });
        let columns = time(times, "filter spans", || {
            let mut columns = hf.into_columns();
            filter_low_hanging_walkable_obstacles(&mut columns, 4);
            filter_ledge_spans(&mut columns, 2, 4);
            filter_walkable_low_height_spans(&mut columns, 2);
            columns
        });
        let mut chf = time(times, "build compact heightfield", || build_compact_heightfield(ctx, 2, 4, columns));
        time(times, "erode walkable area", || erode_walkable_area(1, &mut chf));
        let (min, merge) = (o.min_region_area, o.merge_region_area);
        time(times, "regions: monotone", || build_regions_monotone(ctx, &mut chf, 0, min, merge)).expect("regions");
        time(times, "regions: layers", || build_layer_regions(ctx, &mut chf, 0, min)).expect("regions");
        time(times, "build distance field", || build_distance_field(&mut chf));
        time(times, "regions: watershed", || build_regions(ctx, &mut chf, 0, min, merge)).expect("regions");
        let tessellation = ContourTessellation { wall_edges: true, area_edges: false };
        let contours = time(times, "build contours", || {
            build_contours(ctx, &mut chf, o.max_simplification_error, o.max_edge_length, tessellation)
        });
        let mesh = time(times, "build poly mesh", || build_poly_mesh(ctx, &contours, o.max_vertices_per_poly));
        let detail = time(times, "build detail mesh", || {
            build_poly_mesh_detail(ctx, &mesh, &chf, o.detail_sample_distance, o.detail_sample_max_error)
        });
        if bench.reuse {
            workspace = chf.into_workspace();
        }
        let detail_vertices = detail.vertices.len();
        let nav_mesh = time(times, "build and add tile", || {
            let polys = poly_mesh_to_tile_polys(&mesh);
            let detail = poly_mesh_detail_to_tile_detail_mesh(&polys, detail);
            let origin = [bounds[0], bounds[1], bounds[2]];
            let mut nav_mesh = NavMesh::new(origin, bounds[3] - bounds[0], bounds[5] - bounds[2]);
            nav_mesh.add_tile(Tile::new(TileParams {
                x: 0,
                y: 0,
                layer: 0,
                bounds: mesh.bounds,
                polys,
                detail,
                cell_size: o.cell_size,
                cell_height: o.cell_height,
                walkable_height: o.walkable_height,
                walkable_radius: o.walkable_radius,
                walkable_climb: o.walkable_climb,
            }));
            nav_mesh
        });
        check = nav_mesh.node_capacity() as f64 * 1e6 + detail_vertices as f64;
        for &mut (step, ns) in times {
            match steps.iter_mut().find(|(name, _)| *name == step) {
                Some((_, times)) => times.push(ns),
                None => steps.push((step, vec![ns])),
            }
        }
    }
    for (step, times) in &mut steps {
        print(&format!("{name}{step}"), median(times), check);
    }
}

fn link_count(nav_mesh: Result<NavMesh, BuildError>) -> f64 {
    nav_mesh.expect("a nav mesh").nodes().map(|node| node.links.len()).sum::<usize>() as f64
}

/// Without `workspaces`, every tile is built in new memory.
fn tiled(scene: &Scene, threads: usize, workspaces: Option<&mut Vec<Workspace>>) -> Result<NavMesh, BuildError> {
    let ctx = &mut BuildContext::new();
    let Scene { positions, indices } = scene;
    match workspaces {
        Some(workspaces) => {
            generate_tiled_nav_mesh_with_workspaces(ctx, workspaces, positions, indices, &OPTIONS, TILE_SIZE, threads)
        }
        None => generate_tiled_nav_mesh(ctx, positions, indices, &OPTIONS, TILE_SIZE, threads),
    }
}

/// Without `workspace`, the nav mesh is built in new memory.
fn solo(scene: &Scene, workspace: Option<&mut Workspace>) -> Result<NavMesh, BuildError> {
    let ctx = &mut BuildContext::new();
    match workspace {
        Some(workspace) => {
            generate_solo_nav_mesh_with_workspace(ctx, workspace, &scene.positions, &scene.indices, &OPTIONS)
        }
        None => generate_solo_nav_mesh(ctx, &scene.positions, &scene.indices, &OPTIONS),
    }
}

fn bench_generate(bench: &Bench, name: &str, scene: &Scene) {
    bench_steps(bench, name, scene);
    // The memory of the last build, when builds reuse it.
    let mut workspace = Workspace::new();
    let mut workspaces = Vec::new();
    let reuse = bench.reuse;
    bench.run(&format!("generate/{name}/solo"), 1, || link_count(solo(scene, reuse.then_some(&mut workspace))));
    bench.run(&format!("generate/{name}/tiled"), 1, || link_count(tiled(scene, 1, reuse.then_some(&mut workspaces))));
    bench.run(&format!("generate/{name}/tiled, all cores"), 1, || {
        link_count(tiled(scene, 0, reuse.then_some(&mut workspaces)))
    });
}

/// Raise a box that straddles a tile boundary and put it back. Both directions count in the checksum.
/// A single worker reuses its workspace on both paths, independently of the cold-build benchmarks.
fn bench_edits(bench: &Bench, scene: &Scene) {
    let mut raised = scene.positions.clone();
    let mut changed =
        [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    // The floor and one other box precede this one. Each box has eight vertices.
    for v in raised[48..72].chunks_exact_mut(3) {
        for axis in 0..3 {
            changed[axis] = changed[axis].min(v[axis] as f64);
        }
        v[1] = (v[1] as f64 + 0.9) as f32;
        for axis in 0..3 {
            changed[axis + 3] = changed[axis + 3].max(v[axis] as f64);
        }
    }
    for (name, incremental) in [("edit/world/full", false), ("edit/world/incremental", true)] {
        if !name.contains(&bench.only) {
            continue;
        }
        let mut workspaces = Vec::new();
        let mut mesh = tiled(scene, 1, Some(&mut workspaces)).expect("a nav mesh");
        let mut build = |positions: &[f32]| {
            let ctx = &mut BuildContext::new();
            if incremental {
                update_tiled_nav_mesh_with_workspaces(
                    ctx,
                    &mut workspaces,
                    &mut mesh,
                    positions,
                    &scene.indices,
                    &OPTIONS,
                    TILE_SIZE,
                    1,
                    changed,
                )
                .expect("updated tiles");
            } else {
                mesh = generate_tiled_nav_mesh_with_workspaces(
                    ctx,
                    &mut workspaces,
                    positions,
                    &scene.indices,
                    &OPTIONS,
                    TILE_SIZE,
                    1,
                )
                .expect("a nav mesh");
            }
            mesh.nodes().map(|node| node.links.len()).sum::<usize>() as f64
        };
        bench.run(name, 2, || build(&raised) * 1e6 + build(&scene.positions));
    }
}

const BATCH: usize = 128;

fn bench_queries(bench: &Bench, scene: &str, nav_mesh: &NavMesh) {
    if !bench.includes(&format!("query/{scene}/")) {
        return;
    }
    let add = |name: &str, run: &mut dyn FnMut() -> f64| bench.run(&format!("query/{scene}/{name}"), BATCH, run);
    let mut random = Random::new(1234);
    let filter = &DefaultQueryFilter::default();
    let half_extents = [1.0; 3];
    let point = |random: &mut Random| nav_mesh.find_random_point(filter, || random.next()).expect("a point");
    let far: Vec<_> = (0..BATCH).map(|_| (point(&mut random), point(&mut random))).collect();
    // Short hops, like following a leader.
    let near: Vec<(NearestPoly, Vec3)> = (0..BATCH)
        .map(|_| {
            let a = point(&mut random);
            let p = a.position;
            (a, [p[0] + (random.next() - 0.5) * 4.0, p[1], p[2] + (random.next() - 0.5) * 4.0])
        })
        .collect();
    // Half of the points are off the mesh.
    let points: Vec<Vec3> = (0..BATCH)
        .map(|i| {
            let p = point(&mut random).position;
            if i % 2 == 0 {
                return p;
            }
            [p[0] + (random.next() - 0.5) * 3.0, p[1] + (random.next() - 0.5), p[2] + (random.next() - 0.5) * 3.0]
        })
        .collect();
    fn sum<T>(items: &[T], f: impl FnMut(&T) -> f64) -> f64 {
        items.iter().map(f).fold(0.0, |a, b| a + b)
    }
    let end = |points: &[PathPoint]| points.len() as f64 + points[points.len() - 1].position[0];
    let query = &mut NavMeshQuery::new();
    // Results are written to these again and again, like compare.ts does, so that their lists aren't allocated for
    // every query.
    let path = &mut Path::new();
    let nodes = &mut NodePath::default();
    let straight = &mut StraightPath::default();
    let polys = &mut Vec::new();
    let moved = &mut SurfaceMove::new();

    add("findPath across the mesh", &mut || {
        sum(&far, |(a, b)| {
            let found = query.find_path_into(path, nav_mesh, a.position, b.position, half_extents, filter, 0.0);
            found.expect("a path");
            end(&path.points)
        })
    });
    add("findPath short hops", &mut || {
        sum(&near, |(a, b)| {
            let found = query.find_path_into(path, nav_mesh, a.position, *b, half_extents, filter, 0.0);
            found.map_or(0.0, |()| path.points.len() as f64)
        })
    });
    let mut node_path = |a: &NearestPoly, b: &NearestPoly, raycast_distance| {
        let (from, to) = (a.position, b.position);
        let found =
            query.find_node_path_into(nodes, nav_mesh, a.node_ref, b.node_ref, from, to, filter, raycast_distance);
        assert!(found, "a path");
        nodes.nodes.len() as f64
    };
    add("findNodePath across the mesh", &mut || sum(&far, |(a, b)| node_path(a, b, 0.0)));
    add("findNodePath with raycast shortcuts", &mut || sum(&far, |(a, b)| node_path(a, b, 5.0)));
    // One search for all batches, like the search that compare.ts takes from a pool.
    let mut sliced = SlicedNodePathQuery::new(filter);
    add("sliced search across the mesh", &mut || {
        sum(&far, |(a, b)| {
            sliced.start(nav_mesh, a.node_ref, b.node_ref, a.position, b.position, false);
            while sliced.status() == SlicedStatus::InProgress {
                sliced.update(nav_mesh, 50);
            }
            assert!(sliced.finish_into(nodes, nav_mesh), "a path");
            nodes.nodes.len() as f64
        })
    });
    let paths: Vec<_> = far
        .iter()
        .map(|(a, b)| {
            let path = query.find_node_path(nav_mesh, a.node_ref, b.node_ref, a.position, b.position, filter, 0.0);
            (a, b, path.expect("a path").nodes)
        })
        .collect();
    add("findStraightPath", &mut || {
        sum(&paths, |(a, b, path)| {
            let options = StraightPathOptions::default();
            assert!(nav_mesh.find_straight_path_into(straight, a.position, b.position, path, options), "a path");
            end(&straight.points)
        })
    });
    let smooth = SmoothPathOptions { step_size: 0.5, slop: 0.01, max_points: 512, raycast_distance: 0.0 };
    add("findSmoothPath", &mut || {
        sum(&far, |(a, b)| {
            let found =
                query.find_smooth_path_into(path, nav_mesh, a.position, b.position, half_extents, filter, smooth);
            found.expect("a path");
            end(&path.points)
        })
    });

    let nearest =
        |p: &Vec3, extents| nav_mesh.find_nearest_poly(*p, extents, filter).map_or(0.0, |found| found.position[0]);
    add("findNearestPoly within 1 m", &mut || sum(&points, |p| nearest(p, half_extents)));
    add("findNearestPoly within 5 m", &mut || sum(&points, |p| nearest(p, [5.0; 3])));
    add("queryPolygons in a 4 m box", &mut || {
        sum(&points, |p| {
            let bounds = [p[0] - 2.0, p[1] - 2.0, p[2] - 2.0, p[0] + 2.0, p[1] + 2.0, p[2] + 2.0];
            nav_mesh.query_polygons_into(&bounds, filter, polys);
            polys.len() as f64
        })
    });
    add("getClosestPointOnPoly", &mut || {
        sum(&near, |(a, b)| nav_mesh.closest_point_on_poly(a.node_ref, *b).expect("a polygon").position[1])
    });
    let mut hit = RaycastResult::default();
    add("raycast", &mut || {
        sum(&near, |(a, b)| {
            nav_mesh.raycast_into(&mut hit, a.node_ref, a.position, *b, filter);
            hit.t.min(1.0) + hit.path.len() as f64
        })
    });
    add("moveAlongSurface", &mut || {
        sum(&near, |(a, b)| {
            assert!(query.move_along_surface_into(moved, nav_mesh, a.node_ref, a.position, *b, filter), "a position");
            moved.position[0]
        })
    });
    add("findLocalNeighbourhood within 2 m", &mut || {
        sum(&near, |(a, _)| {
            assert!(
                query.find_local_neighbourhood_into(polys, nav_mesh, a.node_ref, a.position, 2.0, filter),
                "polygons"
            );
            polys.len() as f64
        })
    });
    let mut walls = Vec::new();
    add("getPolyWallSegments", &mut || {
        sum(&near, |(a, _)| {
            walls.clear();
            assert!(nav_mesh.wall_segments_into(a.node_ref, filter, false, &mut walls), "a polygon");
            walls.len() as f64
        })
    });
    add("findRandomPoint", &mut || {
        let mut random = Random::new(1);
        sum(&points, |_| nav_mesh.find_random_point(filter, || random.next()).expect("a point").position[0])
    });
    add("findRandomPointAroundCircle 3 m", &mut || {
        let mut random = Random::new(1);
        sum(&near, |(a, _)| {
            let rand = || random.next();
            let found = query.find_random_point_around_circle(nav_mesh, a.node_ref, a.position, 3.0, filter, rand);
            found.expect("a point").position[0]
        })
    });
}

const CROWD_UPDATES: usize = 100;

/// Simulates a crowd from the start. Every agent gets a new target every 200 updates. The crowd itself is made once,
/// like in compare.ts: what is timed is adding the agents, the updates, and removing the agents.
fn bench_crowd(bench: &Bench, name: &str, nav_mesh: &NavMesh, count: usize, avoid_obstacles: bool) {
    let name = format!("crowd/{name}");
    if !name.contains(&bench.only) {
        return;
    }
    let mut random = Random::new(99);
    let filter = DefaultQueryFilter::default();
    let mut points = |count| -> Vec<NearestPoly> {
        (0..count).map(|_| nav_mesh.find_random_point(&filter, || random.next()).expect("a point")).collect()
    };
    let starts = points(count);
    let targets = points(count * 2);
    let params = AgentParams {
        radius: 0.3,
        height: 1.8,
        max_acceleration: 8.0,
        max_speed: 3.5,
        collision_query_range: 3.0,
        separation_weight: 2.0,
        avoid_obstacles,
        ..AgentParams::default()
    };
    let mut crowd = Crowd::new(0.6);
    bench.run(&name, CROWD_UPDATES, || {
        let ids: Vec<_> =
            starts.iter().map(|start| crowd.add_agent(nav_mesh, start.position, params, filter)).collect();
        let set_target = |crowd: &mut Crowd<_>, i: usize| {
            let target = &targets[i % targets.len()];
            crowd.request_move_target(ids[i % count], target.node_ref, target.position);
        };
        for i in 0..count {
            set_target(&mut crowd, i);
        }
        let mut next = count;
        for update in 0..CROWD_UPDATES {
            while (next as f64) < count as f64 + (count * (update + 1)) as f64 / 200.0 {
                set_target(&mut crowd, next);
                next += 1;
            }
            crowd.update(nav_mesh, 1.0 / 60.0);
        }
        let total =
            crowd.agents().iter().map(|agent| agent.position()[0] + agent.position()[2]).fold(0.0, |a, b| a + b);
        // The last one first: the agents are in a list in the order they were added, and removing from the end of it
        // doesn't move the others.
        for &id in ids.iter().rev() {
            crowd.remove_agent(id);
        }
        total
    });
}

fn main() {
    // Cargo adds `--bench`.
    let only = std::env::args().skip(1).find(|arg| !arg.starts_with("--")).unwrap_or_default();
    let quick = std::env::var("BENCH_QUICK").is_ok_and(|value| value == "1");
    let ms = |normal, fast| Duration::from_millis(if quick { fast } else { normal });
    let reuse = std::env::var("NAVCAT_REUSE").is_ok_and(|value| value == "1");
    let bench = Bench { only, quick, warmup: ms(500, 50), measure: ms(700, 100), sample: ms(10, 2), reuse };

    let nav_test = load_nav_test();
    let world = create_boxes(42, 300, 50.0);
    bench_generate(&bench, "nav-test", &nav_test);
    bench_generate(&bench, "world", &world);
    bench_edits(&bench, &world);
    if bench.includes("query/") {
        bench_queries(&bench, "nav-test", &solo(&nav_test, None).expect("a nav mesh"));
        bench_queries(&bench, "world", &tiled(&world, 0, None).expect("a nav mesh"));
    }
    if bench.includes("crowd/") {
        let nav_mesh = &tiled(&world, 0, None).expect("a nav mesh");
        bench_crowd(&bench, "world, 100 agents", nav_mesh, 100, true);
        bench_crowd(&bench, "world, 1000 agents", nav_mesh, 1000, true);
        bench_crowd(&bench, "world, 1000 agents, without obstacle avoidance", nav_mesh, 1000, false);
        bench_crowd(&bench, "nav-test, 100 agents", &solo(&nav_test, None).expect("a nav mesh"), 100, true);
    }
}
