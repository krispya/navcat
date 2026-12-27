//! Runs the scenarios of `parity/record.ts` and compares every intermediate result with the TypeScript implementation.

mod common;

use std::collections::{HashMap, HashSet};

use common::{Random, Scene, create_boxes, load_nav_test};
use navcat::blocks::*;
use navcat::generate::*;
use navcat::math::{Box3, Vec3};
use navcat::query::*;

// --- recording ---

fn digest(values: &[f64]) -> String {
    let (mut a, mut b) = (0x811c_9dc5u32, 0x1b87_3593u32);
    for value in values {
        // Adding zero turns -0 into 0.
        let bits = (value + 0.0).to_bits();
        for word in [bits as u32, (bits >> 32) as u32] {
            a = (a ^ word).wrapping_mul(0x0100_0193).rotate_left(13);
            b = b.wrapping_add(word).wrapping_mul(0x5bd1_e995);
            b ^= b >> 15;
        }
    }
    format!("{a:08x}{b:08x}")
}

/// Values per section, in the order the sections were first used.
#[derive(Default)]
struct Sections {
    order: Vec<&'static str>,
    values: HashMap<&'static str, Vec<f64>>,
}

impl Sections {
    fn at(&mut self, section: &'static str) -> &mut Vec<f64> {
        self.values.entry(section).or_insert_with(|| {
            self.order.push(section);
            Vec::new()
        })
    }

    fn push(&mut self, section: &'static str, values: impl IntoIterator<Item = f64>) {
        self.at(section).extend(values);
    }
}

/// Collects differences with the recorded digests.
struct Parity {
    golden: HashMap<String, (usize, String)>,
    scenario: String,
    checked: HashSet<String>,
    differences: Vec<String>,
    dump: Option<String>,
}

impl Parity {
    fn new(scenario: &str) -> Self {
        let golden = include_str!("parity/golden.txt")
            .lines()
            .map(|line| {
                let mut parts = line.split(' ');
                let mut next = || parts.next().expect("name, count and digest").to_string();
                let name = next();
                let count = next().parse().expect("a count");
                (name, (count, next()))
            })
            .collect();
        let dump = std::env::var("PARITY_DUMP").ok().map(|dir| format!("{dir}/rust"));
        if let Some(dir) = &dump {
            std::fs::create_dir_all(dir).expect("the dump directory");
        }
        Self { golden, scenario: scenario.into(), checked: HashSet::new(), differences: Vec::new(), dump }
    }

    fn check(&mut self, section: &str, values: &[f64]) {
        let name = format!("{}/{section}", self.scenario);
        self.checked.insert(name.clone());
        match self.golden.get(&name) {
            Some((count, hash)) if *count == values.len() && *hash == digest(values) => {}
            Some((count, _)) => self.differences.push(format!("{name}: {} values, expected {count}", values.len())),
            None => self.differences.push(format!("{name}: not recorded")),
        }
        if let Some(dir) = &self.dump {
            let text: String = values.iter().map(|v| format!("{}\n", v + 0.0)).collect();
            std::fs::write(format!("{dir}/{}", name.replace('/', ".")), text).expect("write a dump");
        }
    }

    fn check_all(&mut self, sections: &Sections) {
        for section in &sections.order {
            self.check(section, &sections.values[section]);
        }
    }
}

impl Drop for Parity {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            fn scenario(name: &str) -> &str {
                name.split('/').next().unwrap_or(name)
            }
            assert!(!self.checked.is_empty());
            let scenarios: HashSet<&str> = self.checked.iter().map(|name| scenario(name)).collect();
            let missing =
                self.golden.keys().filter(|name| scenarios.contains(scenario(name)) && !self.checked.contains(*name));
            self.differences.extend(missing.map(|name| format!("{name}: not checked")));
            assert!(self.differences.is_empty(), "differs from TypeScript:\n{}", self.differences.join("\n"));
        }
    }
}

fn f(value: impl Into<f64>) -> f64 {
    value.into()
}

fn id(node_ref: Option<NodeRef>) -> f64 {
    node_ref.map_or(-1.0, |r| r.to_bits() as f64)
}

// --- generation ---

#[derive(Clone, Copy)]
enum Partition {
    Watershed,
    Monotone,
    Layers,
}

type EditCompact<'a> = &'a dyn Fn(&mut CompactHeightfield, &Box3);
type EditSolid<'a> = &'a dyn Fn(&mut BuildContext, &mut Heightfield);

#[derive(Clone, Copy)]
struct Options<'a> {
    cell_size: f64,
    cell_height: f64,
    radius: i32,
    climb: i32,
    height: i32,
    slope: f64,
    border_size: usize,
    min_region_area: usize,
    merge_region_area: usize,
    max_error: f64,
    max_edge_length: f64,
    max_vertices: usize,
    sample_distance: f64,
    sample_max_error: f64,
    partition: Partition,
    tessellation: ContourTessellation,
    edit: Option<EditCompact<'a>>,
    edit_solid: Option<EditSolid<'a>>,
}

const DEFAULTS: Options = Options {
    cell_size: 0.15,
    cell_height: 0.15,
    radius: 1,
    climb: 4,
    height: 2,
    slope: 45.0,
    border_size: 0,
    min_region_area: 8,
    merge_region_area: 20,
    max_error: 1.3,
    max_edge_length: 12.0,
    max_vertices: 5,
    sample_distance: 0.9,
    sample_max_error: 0.15,
    partition: Partition::Watershed,
    tessellation: ContourTessellation { wall_edges: true, area_edges: false },
    edit: None,
    edit_solid: None,
};

const TESSELLATE_ALL: ContourTessellation = ContourTessellation { wall_edges: true, area_edges: true };

struct BuiltTile {
    bounds: Box3,
    polys: TilePolys,
    detail: TileDetailMesh,
}

fn record_solid(columns: &SpanColumns, out: &mut Vec<f64>) {
    for z in 0..columns.height {
        for x in 0..columns.width {
            for i in columns.column(x, z) {
                out.extend([f(columns.mins[i]), f(columns.maxs[i]), f(columns.areas[i])]);
            }
            out.push(-1.0);
        }
    }
}

/// The memory of earlier builds. With `NAVCAT_REUSE=1` every build works in one of these instead of in new memory, which
/// has to give the same results.
static WORKSPACES: std::sync::Mutex<Vec<Workspace>> = std::sync::Mutex::new(Vec::new());

fn reuses_memory() -> bool {
    std::env::var("NAVCAT_REUSE").is_ok_and(|value| value == "1")
}

fn take_workspace() -> Workspace {
    let kept = if reuses_memory() { WORKSPACES.lock().expect("workspaces").pop() } else { None };
    kept.unwrap_or_default()
}

fn keep_workspace(workspace: Workspace) {
    if reuses_memory() {
        WORKSPACES.lock().expect("workspaces").push(workspace);
    }
}

fn build(scene: &Scene, o: &Options, bounds: Box3, w: usize, h: usize, out: &mut Sections) -> BuiltTile {
    let ctx = &mut BuildContext::new();
    let mut tri_areas = vec![0; scene.indices.len() / 3];
    mark_walkable_triangles(&scene.positions, &scene.indices, &mut tri_areas, o.slope);
    out.push("triangle-areas", tri_areas.iter().map(|&a| f(a)));

    let mut hf = Heightfield::with_workspace(take_workspace(), w, h, bounds, o.cell_size, o.cell_height);
    rasterize_triangles(ctx, &mut hf, &scene.positions, &scene.indices, &tri_areas, o.climb);
    if let Some(edit) = o.edit_solid {
        edit(ctx, &mut hf);
    }
    let mut columns = hf.into_columns();
    record_solid(&columns, out.at("heightfield"));
    filter_low_hanging_walkable_obstacles(&mut columns, o.climb);
    record_solid(&columns, out.at("filter-low-hanging"));
    filter_ledge_spans(&mut columns, o.height, o.climb);
    record_solid(&columns, out.at("filter-ledges"));
    filter_walkable_low_height_spans(&mut columns, o.height);
    record_solid(&columns, out.at("filter-low-height"));

    let mut chf = build_compact_heightfield(ctx, o.height, o.climb, columns);
    for z in 0..h {
        for x in 0..w {
            let cell = chf.cell(x, z);
            out.push("compact", [cell.len() as f64]);
            for i in cell {
                out.push("compact", [f(chf.y[i]), f(chf.h[i]), f(chf.areas[i])]);
                out.push("compact", chf.neighbours[i].map(|n| f(n) - 1.0));
            }
        }
    }
    // Span 0 stands for a missing neighbour.
    let areas = |chf: &CompactHeightfield| chf.areas[1..].iter().map(|&a| f(a)).collect::<Vec<_>>();
    erode_walkable_area(o.radius, &mut chf);
    out.push("erode", areas(&chf));
    if let Some(edit) = o.edit {
        edit(&mut chf, &bounds);
    }
    out.push("areas", areas(&chf));
    match o.partition {
        Partition::Watershed => {
            build_distance_field(&mut chf);
            out.push("distances", [f(chf.max_distance)]);
            out.push("distances", chf.distances[1..].iter().map(|&d| f(d)));
            build_regions(ctx, &mut chf, o.border_size, o.min_region_area, o.merge_region_area)
        }
        Partition::Monotone => {
            build_regions_monotone(ctx, &mut chf, o.border_size, o.min_region_area, o.merge_region_area)
        }
        Partition::Layers => build_layer_regions(ctx, &mut chf, o.border_size, o.min_region_area),
    }
    .expect("regions");
    out.push("regions", [f(chf.max_regions)]);
    out.push("regions", chf.regions[1..].iter().map(|&r| f(r)));

    let contours = build_contours(ctx, &mut chf, o.max_error, o.max_edge_length, o.tessellation);
    out.push("contours", [contours.contours.len() as f64, contours.width as f64, contours.height as f64]);
    out.push("contours", contours.bounds);
    for c in &contours.contours {
        let counts = [c.vertices.len() as f64, c.raw_vertices.len() as f64];
        out.push("contours", [f(c.region), f(c.area), counts[0], counts[1]]);
        out.push("contours", c.vertices.iter().chain(&c.raw_vertices).flatten().map(|&v| f(v)));
    }

    let mut mesh = build_poly_mesh(ctx, &contours, o.max_vertices);
    for i in 0..mesh.poly_count() {
        if mesh.areas[i] == WALKABLE_AREA {
            mesh.areas[i] = 0;
        }
        mesh.flags[i] = if i % 11 == 10 { 2 } else { 1 };
    }
    out.push("poly-mesh", [mesh.vertices.len() as f64, mesh.poly_count() as f64]);
    out.push("poly-mesh", mesh.bounds);
    out.push("poly-mesh", mesh.vertices.iter().flatten().map(|&v| f(v)));
    out.push("poly-mesh", mesh.polys.iter().map(|&v| if v == MESH_NULL_IDX { -1.0 } else { f(v) }));
    out.push("poly-mesh", mesh.regions.iter().map(|&v| f(v)));
    out.push("poly-mesh", mesh.areas.iter().map(|&v| f(v)));

    let detail = build_poly_mesh_detail(ctx, &mesh, &chf, o.sample_distance, o.sample_max_error);
    keep_workspace(chf.into_workspace());
    let mesh_values = |m: &DetailMesh| [m.vertices_base, m.vertices_count, m.triangles_base, m.triangles_count].map(f);
    out.push("detail", detail.meshes.iter().flat_map(mesh_values));
    out.push("detail", detail.vertices.iter().flatten().copied());
    out.push("detail", detail.triangles.iter().flatten().map(|&v| f(v)));

    let polys = poly_mesh_to_tile_polys(&mesh);
    out.push("tile", polys.vertices.iter().flatten().copied());
    for poly in &polys.polys {
        out.push("tile", [f(poly.count)]);
        out.push("tile", polys.indices[poly.range()].iter().chain(&polys.neis[poly.range()]).map(|&v| f(v)));
    }
    let detail = poly_mesh_detail_to_tile_detail_mesh(&polys, detail);
    out.push("tile", detail.meshes.iter().flat_map(mesh_values));
    out.push("tile", detail.vertices.iter().flatten().copied());

    out.push("log-count", [ctx.logs.len() as f64]);
    BuiltTile { bounds: mesh.bounds, polys, detail }
}

fn tile(o: &Options, built: BuiltTile, x: i32, y: i32) -> Tile {
    Tile::new(TileParams {
        x,
        y,
        layer: 0,
        bounds: built.bounds,
        polys: built.polys,
        detail: built.detail,
        cell_size: o.cell_size,
        cell_height: o.cell_height,
        walkable_height: f(o.height) * o.cell_height,
        walkable_radius: f(o.radius) * o.cell_size,
        walkable_climb: f(o.climb) * o.cell_height,
    })
}

fn record_nav_mesh(nav_mesh: &NavMesh) -> Vec<f64> {
    let mut out = Vec::new();
    for index in 0..nav_mesh.node_capacity() {
        let Some(node) = nav_mesh.node_at(index) else {
            out.push(-1.0);
            continue;
        };
        out.extend([id(Some(node.node_ref)), f(node.area), f(node.flags), node.links.len() as f64]);
        for link in &node.links {
            out.extend([id(Some(link.to)), f(link.edge), f(link.side), f(link.bmin), f(link.bmax)]);
        }
    }
    out
}

fn generate(parity: &mut Parity, scene: &Scene, o: &Options, tile_size: usize) -> NavMesh {
    let mut out = Sections::default();
    let bounds = calculate_mesh_bounds(&scene.positions, &scene.indices);
    let (w, h) = calculate_grid_size(&bounds, o.cell_size);
    out.push("bounds", bounds);
    out.push("bounds", [w as f64, h as f64]);
    let nav_mesh = if tile_size == 0 {
        let built = build(scene, o, bounds, w, h, &mut out);
        let b = built.bounds;
        let mut nav_mesh = NavMesh::new([b[0], b[1], b[2]], b[3] - b[0], b[5] - b[2]);
        nav_mesh.add_tile(tile(o, built, 0, 0));
        nav_mesh
    } else {
        let size = tile_size as f64 * o.cell_size;
        let border = o.border_size as f64 * o.cell_size;
        let mut nav_mesh = NavMesh::new([bounds[0], bounds[1], bounds[2]], size, size);
        for x in 0..w.div_ceil(tile_size) {
            for y in 0..h.div_ceil(tile_size) {
                let tile_bounds = [
                    bounds[0] + x as f64 * size - border,
                    bounds[1],
                    bounds[2] + y as f64 * size - border,
                    bounds[0] + (x + 1) as f64 * size + border,
                    bounds[4],
                    bounds[2] + (y + 1) as f64 * size + border,
                ];
                let cells = tile_size + o.border_size * 2;
                let built = build(scene, o, tile_bounds, cells, cells, &mut out);
                if !built.polys.polys.is_empty() {
                    nav_mesh.add_tile(tile(o, built, x as i32, y as i32));
                }
            }
        }
        nav_mesh
    };
    parity.check_all(&out);
    parity.check("nav-mesh", &record_nav_mesh(&nav_mesh));
    nav_mesh
}

// --- queries ---

/// A filter whose cost depends on every argument.
struct Costly;

impl QueryFilter for Costly {
    fn passes(&self, nav_mesh: &NavMesh, node_ref: NodeRef) -> bool {
        nav_mesh.node(node_ref).is_some_and(|node| node.flags & 1 != 0)
    }

    fn cost(
        &self,
        _: &NavMesh,
        a: Vec3,
        b: Vec3,
        previous: Option<NodeRef>,
        current: NodeRef,
        next: Option<NodeRef>,
    ) -> f64 {
        let (x, y, z) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let extra = if previous.is_none() { 0.25 } else { 0.0 } + if next.is_none() { 0.5 } else { 0.0 };
        (x * x + y * y + z * z).sqrt() * (1.0 + (current.index() % 3) as f64 + extra)
    }
}

/// The filters of the scenarios in one type, so that they can be chosen while running.
enum Filter {
    All(AnyQueryFilter),
    Some(DefaultQueryFilter),
    Costly(Costly),
}

impl QueryFilter for Filter {
    fn passes(&self, nav_mesh: &NavMesh, node_ref: NodeRef) -> bool {
        match self {
            Self::All(filter) => filter.passes(nav_mesh, node_ref),
            Self::Some(filter) => filter.passes(nav_mesh, node_ref),
            Self::Costly(filter) => filter.passes(nav_mesh, node_ref),
        }
    }

    fn cost(
        &self,
        nav_mesh: &NavMesh,
        from: Vec3,
        to: Vec3,
        previous: Option<NodeRef>,
        current: NodeRef,
        next: Option<NodeRef>,
    ) -> f64 {
        match self {
            Self::All(filter) => filter.cost(nav_mesh, from, to, previous, current, next),
            Self::Some(filter) => filter.cost(nav_mesh, from, to, previous, current, next),
            Self::Costly(filter) => filter.cost(nav_mesh, from, to, previous, current, next),
        }
    }
}

fn push_refs(out: &mut Vec<f64>, refs: &[NodeRef]) {
    out.push(refs.len() as f64);
    out.extend(refs.iter().map(|&r| id(Some(r))));
}

fn push_found(out: &mut Vec<f64>, found: &Option<NearestPoly>) {
    match found {
        Some(found) => {
            out.extend([1.0, id(Some(found.node_ref))]);
            out.extend(found.position);
        }
        None => out.push(0.0),
    }
}

fn push_points(out: &mut Vec<f64>, points: &[PathPoint]) {
    for point in points {
        let flags = if point.is_end { 1.0 } else { f(point.is_off_mesh_start()) * 2.0 };
        out.extend(point.position);
        out.extend([f(point.kind as u8), flags, id(point.node_ref)]);
    }
}

fn push_path(out: &mut Vec<f64>, path: &Result<Path, PathError>, with_ends: bool) {
    let Ok(path) = path else { return out.push(0.0) };
    out.extend([1.0, f(path.complete)]);
    if with_ends {
        out.extend([id(Some(path.start.node_ref)), id(Some(path.end.node_ref))]);
        out.extend(path.start.position.into_iter().chain(path.end.position));
    }
    out.push(path.points.len() as f64);
    push_points(out, &path.points);
}

fn push_node_path(out: &mut Vec<f64>, path: &Option<NodePath>) {
    let Some(path) = path else { return out.push(0.0) };
    out.extend([1.0, f(path.complete)]);
    push_refs(out, &path.nodes);
}

/// See `runQueries` in `parity/record.ts`.
fn run_queries(parity: &mut Parity, nav_mesh: &NavMesh, seed: u32, count: usize) {
    let mut random = Random::new(seed);
    let mut rand = || random.next();
    let out = &mut Sections::default();
    let query = &mut NavMeshQuery::new();
    let filters = [
        Filter::All(AnyQueryFilter),
        Filter::Some(DefaultQueryFilter { exclude_flags: 2, ..DefaultQueryFilter::default() }),
        Filter::Costly(Costly),
    ];
    let half_extents = [1.0, 1.0, 1.0];

    for i in 0..count {
        let filter = &filters[i % 3];
        let a = nav_mesh.find_random_point(filter, &mut rand);
        let b = nav_mesh.find_random_point(filter, &mut rand);
        push_found(out.at("random-point"), &a);
        push_found(out.at("random-point"), &b);
        let (Some(a), Some(b)) = (a, b) else { continue };
        let p = a.position;
        let near = [p[0] + (rand() - 0.5) * 4.0, p[1] + (rand() - 0.5), p[2] + (rand() - 0.5) * 4.0];
        let radius = 0.2 + rand() * 3.0;
        let around = query.find_random_point_around_circle(nav_mesh, a.node_ref, p, radius, filter, &mut rand);
        push_found(out.at("random-point-around"), &around);

        for extents in [half_extents, [3.0, 2.0, 3.0]] {
            push_found(out.at("nearest-poly"), &nav_mesh.find_nearest_poly(near, extents, filter));
        }
        let bounds = [near[0] - 2.0, near[1] - 1.0, near[2] - 2.0, near[0] + 2.0, near[1] + 1.0, near[2] + 2.0];
        push_refs(out.at("query-polygons"), &nav_mesh.query_polygons(&bounds, filter));

        let closest = nav_mesh.closest_point_on_poly(b.node_ref, near).expect("a polygon");
        out.push("closest-point", [1.0, f(closest.is_over_poly)].into_iter().chain(closest.position));
        let boundary = nav_mesh.closest_point_on_poly_boundary(b.node_ref, near).expect("a polygon");
        out.push("closest-point-boundary", [1.0].into_iter().chain(boundary));

        for target in [near, b.position] {
            let section = out.at("move-along-surface");
            let moved = query.move_along_surface(nav_mesh, a.node_ref, p, target, filter).expect("a valid start");
            section.extend([1.0, id(Some(moved.node_ref))]);
            section.extend(moved.position);
            push_refs(section, &moved.visited);

            let plain = nav_mesh.raycast(a.node_ref, p, target, filter);
            let costs = nav_mesh.raycast_with_costs(a.node_ref, p, target, filter, Some(b.node_ref));
            for r in [plain, costs] {
                out.push("raycast", [r.t].into_iter().chain(r.hit_normal));
                out.push("raycast", [r.hit_edge.map_or(-1.0, |edge| edge as f64), r.path_cost]);
                push_refs(out.at("raycast"), &r.path);
            }
        }

        let radius = 0.5 + rand() * 3.0;
        let near_polys =
            query.find_local_neighbourhood(nav_mesh, a.node_ref, p, radius, filter).expect("a valid start");
        out.push("local-neighbourhood", [1.0]);
        push_refs(out.at("local-neighbourhood"), &near_polys);
        for portals in [false, true] {
            let walls = nav_mesh.wall_segments(a.node_ref, filter, portals).expect("a polygon");
            out.push("wall-segments", [1.0, walls.len() as f64]);
            out.push("wall-segments", walls.iter().flat_map(|wall| wall.start.into_iter().chain(wall.end)));
            out.push("wall-segments", walls.iter().map(|wall| id(wall.node_ref)));
        }

        let (from, to) = (a.node_ref, b.node_ref);
        let node_path = query.find_node_path(nav_mesh, from, to, p, b.position, filter, 0.0);
        push_node_path(out.at("node-path"), &node_path);
        let nodes = query.search_nodes();
        let mut sorted: Vec<&SearchNode> = nodes.iter().collect();
        sorted.sort_by_key(|node| (node.node_ref, node.side()));
        for n in sorted {
            let values = [id(Some(n.node_ref)), f(n.side()), f(n.is_open()), f(n.is_closed()), n.cost, n.total];
            out.push("node-path-search", values);
            out.push("node-path-search", [id(n.parent().map(|i| nodes[i].node_ref))].into_iter().chain(n.position));
        }
        let any_angle = query.find_node_path(nav_mesh, from, to, p, b.position, filter, 5.0);
        push_node_path(out.at("node-path-any-angle"), &any_angle);
        let node_path = node_path.expect("valid nodes");

        for any_angle in [false, true] {
            let section = out.at("sliced");
            let mut sliced = SlicedNodePathQuery::new(filter);
            sliced.start(nav_mesh, from, to, p, b.position, any_angle);
            // Every other search is cut short, and finished against another path.
            let partial = i % 2 == 1;
            let mut budget = if partial { 12 } else { i32::MAX };
            while sliced.status() == SlicedStatus::InProgress && budget > 0 {
                section.push(sliced.update(nav_mesh, 5) as f64);
                budget -= 5;
            }
            section.extend(match sliced.status() {
                SlicedStatus::Complete => [1.0, 0.0, 0.0],
                SlicedStatus::Partial => [1.0, 1.0, 0.0],
                SlicedStatus::InProgress => [0.0, 0.0, 1.0],
                SlicedStatus::NotStarted | SlicedStatus::Failed => [0.0, 0.0, 0.0],
            });
            let path =
                if partial { sliced.finish_partial(nav_mesh, &node_path.nodes) } else { sliced.finish(nav_mesh) };
            match path {
                Some(path) => {
                    section.push(1.0);
                    push_refs(section, &path.nodes);
                }
                None => section.push(0.0),
            }
        }

        // Also a path with a gap.
        let mut broken = node_path.nodes.clone();
        if broken.len() >= 3 {
            broken.remove(broken.len() - 3);
        }
        for path in [&node_path.nodes, &broken] {
            for crossings in [Crossings::None, Crossings::All, Crossings::Areas] {
                for max_points in [None, Some(1), Some(4)] {
                    let section = out.at("straight-path");
                    let options = StraightPathOptions { max_points, crossings };
                    let Some(straight) = nav_mesh.find_straight_path(p, b.position, path, options) else {
                        section.push(0.0);
                        continue;
                    };
                    section.extend([1.0, f(straight.partial), f(straight.max_points_reached)]);
                    section.push(straight.points.len() as f64);
                    push_points(section, &straight.points);
                }
            }
        }

        for raycast_distance in [0.0, 3.0] {
            let path = query.find_path(nav_mesh, near, b.position, half_extents, filter, raycast_distance);
            push_path(out.at("path"), &path, true);
        }
        if i % 4 == 0 {
            let options = SmoothPathOptions { step_size: 0.5, slop: 0.01, max_points: 128, raycast_distance: 0.0 };
            let path = query.find_smooth_path(nav_mesh, p, b.position, half_extents, filter, options);
            push_path(out.at("smooth-path"), &path, false);
        }
        if i % 16 == 0 {
            let flood = flood_fill_nav_mesh(nav_mesh, &[a.node_ref]);
            push_refs(out.at("flood-fill"), &flood.reachable);
            out.push("flood-fill", flood.unreachable.iter().map(|&r| id(Some(r))));
        }
    }
    parity.check_all(out);
}

/// See `churn` in `parity/record.ts`.
fn churn(parity: &mut Parity, nav_mesh: &mut NavMesh, seed: u32) {
    let mut random = Random::new(seed);
    let mut rand = || random.next();
    let ids: Vec<u32> = (0..12)
        .map(|i| {
            let mut point = || nav_mesh.find_random_point(&AnyQueryFilter, &mut rand).expect("a point").position;
            let (mut start, mut end) = (point(), point());
            // Some start in the air, or connect to nothing.
            if i % 4 == 3 {
                start[1] += 0.3;
            }
            if i == 7 {
                end[1] += 100.0;
            }
            let bidirectional = i % 3 != 0;
            nav_mesh.add_off_mesh_connection(OffMeshConnection {
                start,
                end,
                radius: 0.5,
                bidirectional,
                flags: 1,
                area: 5,
            })
        })
        .collect();
    nav_mesh.remove_off_mesh_connection(ids[4]);
    let connected: Vec<f64> = ids.iter().map(|&id| f(nav_mesh.is_connected(id))).collect();
    parity.check("off-mesh/connected", &connected);
    parity.check("off-mesh/nav-mesh", &record_nav_mesh(nav_mesh));

    let positions: Vec<_> = nav_mesh.tiles().map(|tile| (tile.x, tile.y, tile.layer)).collect();
    if positions.len() > 4 {
        let remove = |&(x, y, layer): &(i32, i32, i32)| nav_mesh.remove_tile(x, y, layer).expect("a tile");
        let removed: Vec<Tile> = positions.iter().skip(1).step_by(3).map(remove).collect();
        parity.check("removed-tiles/nav-mesh", &record_nav_mesh(nav_mesh));
        for tile in removed.iter().rev() {
            nav_mesh.add_tile(tile.clone());
        }
        // Replaces a tile that is already there.
        nav_mesh.add_tile(removed[removed.len() - 1].clone());
        parity.check("readded-tiles/nav-mesh", &record_nav_mesh(nav_mesh));
    }
}

// --- crowds ---

fn agent_params(i: usize, rand: &mut Random) -> AgentParams {
    let flag = |bit: usize| (i % 32) & bit != 0;
    AgentParams {
        radius: 0.1 + rand.next() * 0.3,
        height: 0.5 + rand.next(),
        max_acceleration: 4.0 + rand.next() * 16.0,
        max_speed: 1.0 + rand.next() * 4.0,
        collision_query_range: 1.0 + rand.next() * 3.0,
        path_optimization_range: i.is_multiple_of(5).then_some(3.0),
        separation_weight: rand.next() * 3.0,
        anticipate_turns: flag(1),
        avoid_obstacles: flag(2),
        separate: flag(4),
        optimize_visibility: flag(8),
        optimize_topology: flag(16),
        obstacle_avoidance: ObstacleAvoidanceParams {
            adaptive_divisions: 5 + i % 4,
            adaptive_rings: 1 + i % 3,
            ..ObstacleAvoidanceParams::default()
        },
        auto_traverse_off_mesh_connections: !i.is_multiple_of(7),
    }
}

/// Agents get random targets, velocities and resets. A third of them starts in a small area.
fn run_crowd(
    parity: &mut Parity,
    nav_mesh: &mut NavMesh,
    seed: u32,
    count: usize,
    updates: usize,
    mut on_update: impl FnMut(&mut NavMesh, usize),
) {
    let rand = &mut Random::new(seed);
    let filter = DefaultQueryFilter::default();
    let mut crowd = Crowd::new(0.6);
    crowd.max_iterations_per_update = 100;
    crowd.max_iterations_per_agent = 40;
    crowd.quick_search_iterations = 8;
    let random_point =
        |nav_mesh: &NavMesh, rand: &mut Random| nav_mesh.find_random_point(&filter, || rand.next()).expect("a point");
    let mut query = NavMeshQuery::new();
    let mut ids: Vec<AgentId> = Vec::new();
    let center = random_point(nav_mesh, rand);
    for i in 0..count {
        let mut position = random_point(nav_mesh, rand).position;
        if i % 3 == 0 {
            let (node_ref, center) = (center.node_ref, center.position);
            let rand = || rand.next();
            let found = query.find_random_point_around_circle(nav_mesh, node_ref, center, 1.5, &filter, rand);
            position = found.expect("a point").position;
        }
        if i % 30 == 3 {
            position = crowd.agent(ids[i - 3]).expect("an agent").position();
        }
        if i % 20 == 5 {
            position[1] += 50.0;
        }
        ids.push(crowd.add_agent(nav_mesh, position, agent_params(i, rand), filter));
    }
    let (mut motion, mut states, mut paths, mut surroundings) = (vec![], vec![], vec![], vec![]);
    for update in 0..updates {
        for i in 0..if update == 0 { count } else { 2 } {
            let agent = if update == 0 { i } else { (rand.next() * ids.len() as f64) as usize };
            let action = rand.next();
            let target = random_point(nav_mesh, rand);
            if action < 0.8 {
                crowd.request_move_target(ids[agent], target.node_ref, target.position);
            } else if action < 0.9 {
                crowd.request_move_velocity(ids[agent], [rand.next() * 4.0 - 2.0, 0.0, rand.next() * 4.0 - 2.0]);
            } else if action < 0.95 {
                crowd.reset_move_target(ids[agent]);
            } else if action < 0.98 {
                crowd.complete_off_mesh_connection(ids[agent]);
            } else {
                assert!(crowd.remove_agent(ids.remove(agent)));
                ids.push(crowd.add_agent(nav_mesh, target.position, agent_params(update, rand), filter));
            }
        }
        on_update(nav_mesh, update);
        crowd.update(nav_mesh, if update % 10 == 0 { 0.1 } else { 1.0 / 30.0 });
        for &agent_id in &ids {
            let agent = crowd.agent(agent_id).expect("an agent");
            motion.extend([agent.position(), agent.velocity(), agent.desired_velocity()].concat());
            // The values of the constants in TypeScript.
            states.push(match agent.state() {
                AgentState::Invalid => 0.0,
                AgentState::Walking => 1.0,
                AgentState::OffMesh => 2.0,
            });
            states.push(match agent.target_state() {
                TargetState::None => 0.0,
                TargetState::Failed => 1.0,
                TargetState::Following => 2.0,
                TargetState::Requested => 3.0,
                TargetState::WaitingForPath => 5.0,
                TargetState::Velocity => 6.0,
            });
            states.extend([f(agent.is_path_partial()), f(agent.is_at_target(0.5))]);
            states.push(agent.crossing().map_or(-1.0, |crossing| crossing.time));
            if update % 5 > 0 {
                continue;
            }
            let corridor = agent.corridor();
            paths.extend(corridor.position());
            paths.extend(corridor.target());
            paths.push(corridor.path().len() as f64);
            // TypeScript uses -1 for invalid refs.
            let is_known = |node_ref: &NodeRef| node_ref.to_bits() != u64::MAX;
            paths.extend(corridor.path().iter().map(|&node_ref| id(Some(node_ref).filter(is_known))));
            for corner in agent.corners() {
                paths.extend(corner.position);
                paths.extend([id(corner.node_ref), f(corner.kind == NodeKind::OffMeshConnection)]);
            }
            let neighbours: Vec<f64> = crowd
                .neighbours(agent_id)
                .map(|other| ids.iter().position(|&id| id == other.id()).expect("an agent") as f64)
                .collect();
            surroundings.push(neighbours.len() as f64);
            surroundings.extend(neighbours);
            for wall in agent.boundary().segments() {
                surroundings.extend([wall.start, wall.end].concat());
            }
        }
    }
    parity.check("motion", &motion);
    parity.check("states", &states);
    parity.check("paths", &paths);
    parity.check("surroundings", &surroundings);
}

#[test]
fn obstacle_avoidance() {
    let rand = &mut Random::new(14);
    let point = |rand: &mut Random, size: f64| {
        [(rand.next() - 0.5) * size, (rand.next() - 0.5) * 0.2, (rand.next() - 0.5) * size]
    };
    let (mut adaptive, mut grid) = (Vec::new(), Vec::new());
    for i in 0..2000 {
        let mut avoidance = ObstacleAvoidance::new();
        let position = point(rand, 1.0);
        for _ in 0..i % 12 {
            let position = point(rand, 6.0);
            let radius = 0.1 + rand.next() * 0.4;
            avoidance.add_body(Body {
                position,
                radius,
                velocity: point(rand, 4.0),
                desired_velocity: point(rand, 4.0),
            });
        }
        for j in 0..i % 5 {
            let (start, end) = (point(rand, 5.0), point(rand, 5.0));
            avoidance.add_wall(if j == 3 { position } else { start }, end);
        }
        let params = ObstacleAvoidanceParams {
            velocity_bias: rand.next() * 0.8,
            desired_velocity_weight: rand.next() * 3.0,
            current_velocity_weight: rand.next() * 2.0,
            side_weight: rand.next() * 2.0,
            impact_time_weight: rand.next() * 4.0,
            horizon_time: 0.5 + rand.next() * 3.0,
            grid_size: 5 + i % 20,
            adaptive_divisions: 1 + i % 33,
            adaptive_rings: 1 + i % 4,
            adaptive_depth: 1 + i % 6,
        };
        let radius = 0.1 + rand.next() * 0.4;
        let max_speed = if i % 50 == 7 { 0.0 } else { 1.0 + rand.next() * 4.0 };
        let velocity = point(rand, 4.0);
        let desired_velocity = if i % 25 == 3 { [0.0; 3] } else { point(rand, 4.0) };
        let agent = Body { position, velocity, desired_velocity, radius };
        adaptive.extend(avoidance.sample_adaptive(&agent, max_speed, &params));
        grid.extend(avoidance.sample_grid(&agent, max_speed, &params));
    }
    let mut parity = Parity::new("obstacle-avoidance");
    parity.check("adaptive", &adaptive);
    parity.check("grid", &grid);
}

// --- scenarios ---

#[test]
fn nav_test() {
    let mut parity = Parity::new("nav-test");
    let mut nav_mesh = generate(&mut parity, &load_nav_test(), &DEFAULTS, 0);
    run_queries(&mut parity, &nav_mesh, 1, 150);
    churn(&mut parity, &mut nav_mesh, 2);
    parity.scenario = "nav-test-off-mesh".into();
    run_queries(&mut parity, &nav_mesh, 3, 150);
}

#[test]
fn nav_test_tiled() {
    let mut parity = Parity::new("nav-test-tiled");
    let mut nav_mesh = generate(&mut parity, &load_nav_test(), &Options { border_size: 4, ..DEFAULTS }, 32);
    run_queries(&mut parity, &nav_mesh, 4, 150);
    churn(&mut parity, &mut nav_mesh, 5);
    parity.scenario = "nav-test-tiled-off-mesh".into();
    run_queries(&mut parity, &nav_mesh, 6, 150);
}

#[test]
fn nav_test_monotone() {
    let o = Options {
        partition: Partition::Monotone,
        max_vertices: 6,
        max_edge_length: 0.0,
        sample_distance: 0.0,
        ..DEFAULTS
    };
    generate(&mut Parity::new("nav-test-monotone"), &load_nav_test(), &o, 0);
}

#[test]
fn nav_test_layers() {
    let o = Options {
        partition: Partition::Layers,
        border_size: 3,
        radius: 0,
        max_vertices: 3,
        max_error: 0.5,
        tessellation: TESSELLATE_ALL,
        ..DEFAULTS
    };
    generate(&mut Parity::new("nav-test-layers"), &load_nav_test(), &o, 48);
}

#[test]
fn nav_test_fine() {
    let o = Options {
        cell_size: 0.05,
        cell_height: 0.05,
        radius: 3,
        climb: 8,
        height: 12,
        sample_distance: 0.3,
        sample_max_error: 0.05,
        ..DEFAULTS
    };
    generate(&mut Parity::new("nav-test-fine"), &load_nav_test(), &o, 0);
}

#[test]
fn nav_test_areas() {
    let edit = |chf: &mut CompactHeightfield, b: &Box3| {
        let (x, y, z) = ((b[0] + b[3]) / 2.0, b[1], (b[2] + b[5]) / 2.0);
        mark_box_area(&[x - 3.0, y, z - 4.0, x + 1.0, y + 2.0, z - 2.0], 2, chf);
        mark_cylinder_area([x + 3.0, y, z + 2.0], 1.7, 3.0, 3, chf);
        let convex = [[x - 2.0, 0.0, z + 1.0], [x, 0.0, z + 4.0], [x + 2.0, 0.0, z + 1.5], [x + 0.5, 0.0, z - 0.5]];
        mark_convex_poly_area(&convex, y, y + 4.0, 4, chf);
        mark_rotated_box_area([x - 3.0, y + 1.0, z + 3.0], [1.5, 1.0, 0.5], 0.0, 5, chf);
        let threshold = |area, walkable_radius_voxels| WalkableRadiusThreshold { area, walkable_radius_voxels };
        erode_and_mark_walkable_areas(1, &[threshold(7, 5), threshold(6, 3)], chf);
        median_filter_walkable_area(chf);
    };
    let o = Options { edit: Some(&edit), tessellation: TESSELLATE_ALL, ..DEFAULTS };
    let mut parity = Parity::new("nav-test-areas");
    let nav_mesh = generate(&mut parity, &load_nav_test(), &o, 0);
    run_queries(&mut parity, &nav_mesh, 7, 60);
}

/// Shapes on top of the triangles.
fn add_shapes(ctx: &mut BuildContext, hf: &mut Heightfield, rand: &mut Random) {
    fn point(rand: &mut Random) -> Vec3 {
        [rand.next() * 20.0 - 10.0, rand.next() * 3.0 - 1.2, rand.next() * 20.0 - 10.0]
    }
    fn offset(rand: &mut Random, s: f64) -> Vec3 {
        [(rand.next() - 0.5) * s, (rand.next() - 0.5) * s, (rand.next() - 0.5) * s]
    }
    let plus = |a: Vec3, b: Vec3| [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    for i in 0..6 {
        let center = point(rand);
        rasterize_sphere(ctx, hf, center, 0.2 + rand.next(), 1, 4);
        let a = point(rand);
        let b = plus(a, offset(rand, 5.0));
        rasterize_capsule(ctx, hf, a, b, 0.2 + rand.next() * 0.6, 0, 4);
        let a = point(rand);
        let b = plus(a, if i % 2 == 1 { [0.0, 1.5, 0.0] } else { offset(rand, 5.0) });
        rasterize_cylinder(ctx, hf, a, b, 0.2 + rand.next() * 0.6, 1, 4);
        let [x, y, z] = offset(rand, 1.0);
        let s = 0.3 + rand.next();
        let half_edges = [[s, y, 0.0], [-y * 0.5, s * 0.5, 0.0], [0.0, 0.0, 0.4 + x * 0.3 + z * 0.1]];
        rasterize_box(ctx, hf, point(rand), half_edges, 1, 4);
        let v = [point(rand), offset(rand, 4.0), offset(rand, 4.0), offset(rand, 4.0)];
        let vertices = [v[0], plus(v[0], v[1]), plus(v[0], v[2]), plus(v[0], v[3])];
        rasterize_convex(ctx, hf, &vertices, &[[0, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]], 1, 4);
    }
}

fn boxes(seed: u32) {
    // The recorded random numbers run on from one tile to the next.
    let rand = std::cell::RefCell::new(Random::new(seed + 100));
    let edit = |ctx: &mut BuildContext, hf: &mut Heightfield| add_shapes(ctx, hf, &mut rand.borrow_mut());
    let odd = seed % 2 == 1;
    let o = Options {
        partition: [Partition::Watershed, Partition::Monotone, Partition::Layers][seed as usize % 3],
        border_size: if odd { 0 } else { 3 },
        cell_height: 0.1,
        height: 9,
        climb: 4,
        edit_solid: Some(&edit),
        ..DEFAULTS
    };
    let mut parity = Parity::new(&format!("boxes-{seed}"));
    let nav_mesh = generate(&mut parity, &create_boxes(seed, 15 * seed, 10.0), &o, if odd { 0 } else { 40 });
    run_queries(&mut parity, &nav_mesh, seed + 200, 60);
}

#[test]
fn boxes_1() {
    boxes(1);
}
#[test]
fn boxes_2() {
    boxes(2);
}
#[test]
fn boxes_3() {
    boxes(3);
}
#[test]
fn boxes_4() {
    boxes(4);
}
#[test]
fn boxes_5() {
    boxes(5);
}
#[test]
fn boxes_6() {
    boxes(6);
}

const BLOCK_OPTIONS: NavMeshOptions = NavMeshOptions {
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

#[test]
fn blocks() {
    let mut parity = Parity::new("blocks");
    let scenes = [("nav-test", load_nav_test()), ("boxes", create_boxes(9, 80, 10.0))];
    let (positions, indices) =
        merge_positions_and_indices(scenes.iter().map(|(_, s)| (&s.positions[..], &s.indices[..])));
    parity.check("merged-positions", &positions.into_iter().map(f).collect::<Vec<_>>());
    parity.check("merged-indices", &indices.into_iter().map(f).collect::<Vec<_>>());

    for (name, scene) in &scenes {
        let ctx = &mut BuildContext::new();
        let solo = generate_solo_nav_mesh(ctx, &scene.positions, &scene.indices, &BLOCK_OPTIONS).expect("a nav mesh");
        parity.check(&format!("{name}/solo"), &record_nav_mesh(&solo));
        for threads in [1, 4, 0] {
            let tiled = generate_tiled_nav_mesh(ctx, &scene.positions, &scene.indices, &BLOCK_OPTIONS, 32, threads);
            parity.check(&format!("{name}/tiled"), &record_nav_mesh(&tiled.expect("a nav mesh")));
        }
    }
}

#[test]
fn crowd() {
    let scene = load_nav_test();
    let nav_mesh = generate_solo_nav_mesh(&mut BuildContext::new(), &scene.positions, &scene.indices, &BLOCK_OPTIONS);
    let mut nav_mesh = nav_mesh.expect("a nav mesh");
    let mut parity = Parity::new("crowd");
    churn(&mut parity, &mut nav_mesh, 11);
    run_crowd(&mut parity, &mut nav_mesh, 12, 120, 600, |_, _| {});
}

#[test]
fn crowd_stacked() {
    let scene = load_nav_test();
    let nav_mesh = generate_solo_nav_mesh(&mut BuildContext::new(), &scene.positions, &scene.indices, &BLOCK_OPTIONS);
    let nav_mesh = nav_mesh.expect("a nav mesh");
    let rand = &mut Random::new(15);
    let filter = DefaultQueryFilter::default();
    let mut crowd = Crowd::new(0.6);
    let start = nav_mesh.find_random_point(&filter, || rand.next()).expect("a point");
    let end = nav_mesh.find_random_point(&filter, || rand.next()).expect("a point");
    let params = agent_params(0, rand);
    for _ in 0..4 {
        let id = crowd.add_agent(&nav_mesh, start.position, params, filter);
        crowd.request_move_target(id, end.node_ref, end.position);
    }
    let mut motion = Vec::new();
    for _ in 0..100 {
        crowd.update(&nav_mesh, 1.0 / 30.0);
        for agent in crowd.agents() {
            motion.extend([agent.position(), agent.velocity()].concat());
        }
    }
    Parity::new("crowd-stacked").check("motion", &motion);
}

#[test]
fn crowd_changing_tiles() {
    let scene = create_boxes(9, 80, 10.0);
    let ctx = &mut BuildContext::new();
    let nav_mesh = generate_tiled_nav_mesh(ctx, &scene.positions, &scene.indices, &BLOCK_OPTIONS, 32, 0);
    let mut nav_mesh = nav_mesh.expect("a nav mesh");
    let positions: Vec<_> = nav_mesh.tiles().map(|tile| (tile.x, tile.y, tile.layer)).skip(1).step_by(3).collect();
    let mut removed = Vec::new();
    let mut parity = Parity::new("crowd-changing-tiles");
    run_crowd(&mut parity, &mut nav_mesh, 13, 80, 400, |nav_mesh, update| {
        if update == 150 {
            let remove = |&(x, y, layer): &(i32, i32, i32)| nav_mesh.remove_tile(x, y, layer).expect("a tile");
            removed = positions.iter().map(remove).collect();
        }
        if update == 250 {
            for tile in removed.drain(..) {
                nav_mesh.add_tile(tile);
            }
        }
    });
}
