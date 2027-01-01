# navcat on Koota

An experiment: [navcat](../README.md) rebuilt on [Koota](https://github.com/pmndrs/koota) and `math` tuples, with the algorithms of the [Rust port](../rust/README.md). It covers generating nav meshes, path queries and crowds. The question is how close idiomatic Koota gets to Rust, and what in Koota stands in the way.

Results are **bit-identical** to navcat and the Rust port. The tests compare digests of every value in the same 17 scenarios.

This port is unpublished. It uses `koota@0.7.0-canary.cde2e8b`, which has [tables as records](https://github.com/pmndrs/koota/pull/548). See [what they bring](#tables-as-records-measured). The times below were measured on `0.7.0-canary.8c54bf1`. The newer one is level with it: its [faster walks over typed columns](https://github.com/pmndrs/koota/pull/560) apply to six walks of a crowd, which are too small a part of an update to show.

The [benchmarks](#benchmarks) and the comparison with [WebAssembly](#rust-as-webassembly) were measured on 29 December 2026, just before the source was split into [domains](#the-domains). Next to that version, the current one takes about 1% longer for queries on average, and is level for crowds and builds. The largest difference is `getPolyWallSegments`, with 2% on `world` and 7% on `nav-test`, about 1.5 ns. Sections that compare two ways to do something are of the version they were tried in, so their times differ from those tables.

Since then the build moved out of the world into [plain data](#the-data), on 1 January 2027. Next to the version before, measured in turns on the same machine: queries 0.94 to 1.04x with a median of 0.99x, builds and tile edits 0.98 to 1.02x, each step of a build 0.95 to 1.03x, and crowds 0.97 to 1.05x. The sections below on tables in a build describe the version where its data were Koota tables.

## Usage

```ts
const world = createWorld(); // the one of this package, with the traits of every domain
const { generateSoloNavMesh } = generateActions(world);
generateSoloNavMesh(positions, indices, options);

// Results are written to an object that can be used again.
const path = createPath();
findPath(path, world, [1, 0, 1], [9, 0, 9], [1, 1, 1], createFilter());

const { addAgent, requestMoveTarget } = crowdActions(world);
const agent = addAgent([1, 0, 1], { maxSpeed: 3 });
agent.add(Separation, ObstacleAvoidance);

const target = createNearestPoly();
findNearestPoly(target, world, [9, 0, 9], [1, 1, 1], createFilter());
requestMoveTarget(agent, target.ref, target.position);

updateCrowd(world, 1 / 60); // every frame
```

[`tests/usage.test.ts`](tests/usage.test.ts) has all of it.

### Updating a tiled nav mesh

Build once in a world, then pass the bounds of an edit to the same action.

```ts
const { generateTiledNavMesh } = generateActions(world);
generateTiledNavMesh(positions, indices, options);

// After moving geometry, include both the old and new positions of every affected triangle.
generateTiledNavMesh(positions, indices, options, changedBounds);
```

Pass the complete current geometry each time. `changedBounds` is a world-space box `[minX, minY, minZ, maxX, maxY, maxZ]`. The generator rebuilds the triangle index, then replaces only tiles whose padded bounds touch the box on the xz plane. A tile that becomes empty is removed. Polygons in untouched tiles keep their entities. Refresh any path that used a replaced polygon.

Omitting the box, changing the scene bounds or changing any build setting triggers a full build. See [the edit tests](tests/tiled-updates.test.ts).

## The domains

Each folder of [`src`](src) owns one concept, and only imports from folders above it in these tables.

The nav mesh and what runs on it:

| domain | what it owns |
| --- | --- |
| [`nav-mesh`](src/nav-mesh) | the polygons, tiles and off-mesh connections, what a tile is made from, and what is at a position |
| [`query`](src/query) | how to get from one place to another: searches, paths and rays |
| [`crowd`](src/crowd) | agents that follow a path over the nav mesh, and push each other apart |
| [`avoidance`](src/avoidance) | how agents steer around each other and around walls, for the agents that ask for it |

Making one from a scene, a step per domain. None of these is in a world: a step is a function that takes plain data and fills the next.

| domain | what it owns |
| --- | --- |
| [`build-log`](src/build-log) | what went wrong in a build, and how long its steps took |
| [`input-mesh`](src/input-mesh) | the triangles of a scene: which can be walked on, and which are near each other |
| [`heightfield`](src/heightfield) | the solid space of a scene, as spans in a grid |
| [`compact-heightfield`](src/compact-heightfield) | the open space above the solid one, and its areas |
| [`regions`](src/regions) | how the open space is divided |
| [`contours`](src/contours) | the outlines of the regions |
| [`poly-mesh`](src/poly-mesh) | the convex polygons inside the outlines |
| [`detail-mesh`](src/detail-mesh) | the height of the surface inside each polygon |
| [`generate`](src/generate) | how a scene becomes a nav mesh: the order of the steps above |

A folder is a domain when it has state that only it writes, and commands or steps of its own. The files say which:

- **`traits.ts` is its state in the world.**
- **`actions.ts` has commands**, which change that state with data of the caller, like `addTile`.
- **`systems.ts` has steps on the world**, which work on what is in it, and which something else puts in order.
- **`data.ts` is what a step of a build works on**, as plain rows, and **`steps.ts` has the steps**, each in [`step()`](#how-the-source-becomes-fast): `buildContours(log, compact, partition, contourSet, ...)` reads what came before it and fills its own.
- **Other files are named after what they do.** A function that only reads, like a query, is just a function.

Two places put systems in order. [`schedule.ts`](src/schedule.ts) has the update of a crowd, with the systems of `crowd` and `avoidance`. [`generate/build-tile.ts`](src/generate/build-tile.ts) has the steps that make a tile. [`world.ts`](src/world.ts) has `createWorld`, which gives a world the traits of every domain, and `prepareWorld` for a world that comes from somewhere else or was reset. [`shared`](src/shared) has tools that are no concept of the app: geometry, lists, [plain rows](src/shared/rows.ts), and a sort with the memory it needs.

## The data

There are no classes. **A world holds what lives**: the nav mesh, its searches and its agents. **A build is plain data** that one step hands to the next, and nothing of it is left when the tile is made.

| what | how it is stored |
| --- | --- |
| a polygon or off-mesh connection that paths go through | an entity with `Node`, which has its row in the table `Nodes` |
| the tile or off-mesh connection a node belongs to | the relation `PartOf`, from the node to the entity of its tile or connection |
| a tile | an entity with `Tile` and `TileRows`, which hold its position, what it was made from and where its rows are |
| the tiles at a position | the identifier `TileAt` |
| an off-mesh connection | an entity with the machine `Attachment`: `Detached` or `Attached` |
| a search that is spread out over time | an entity with `PathSearch` and the machine `SearchState`: `Ready`, `InProgress`, `Complete`, `Unreachable`, `Failed` |
| an agent | an entity with the machines `Locomotion` (`Walking`, `Crossing`, `OffNavMesh`) and `Navigation` (`Idle`, `Steered`, `Requested`, `Waiting`, `Following`, `Lost`) |
| the grid and counts of the nav mesh, the settings of a crowd and of a tiled build | small traits of the world |
| the steps of a build: spans, regions, contours, meshes | [plain rows](src/shared/rows.ts) in the `data.ts` of each step, like [`regions/data.ts`](src/regions/data.ts). One [`Build`](src/generate/build.ts) has all of them, and every world uses the same one |
| what a query or an update needs for a moment: tiles under a box, openings of an edge, velocities to try | plain rows next to the function that uses them |

Fifteen tables are owned by the world and not spread over entities. Each is there for one of three reasons:

| tables | why not entities |
| --- | --- |
| **The graph that searches walk**: `Nodes`, `Links`, `Points`, `Faces`, `OutlineEdges`, `Neighbours`, `BvNodes`, `Tiles`, `TileNodes` in [`nav-mesh/traits.ts`](src/nav-mesh/traits.ts) | A search jumps from one polygon to the next and reads a few fields of each. That is a walk and not a scan, and by entity it took [1.2 to 1.55 times as long](#entities-as-references-measured). A tile has its polygons as one range of rows, in an order that results depend on |
| **The memory of searches**: `Searches`, `Visits`, `OpenVisits`, `VisitSlots` in [`query/traits.ts`](src/query/traits.ts) | A search has a fixed block of visits that it indexes by number, and a query can't spawn while it runs |
| **The bodies of an update**: `Bodies`, `NearbyBodies` in [`crowd/traits.ts`](src/crowd/traits.ts) | Every agent reads the position and velocity of up to 32 others, as they were at the start of the update. Reading one field of a neighbour by entity made an update 3 to 7% slower |

The test for a table: the hot loop jumps between rows instead of visiting all of them, rows don't come and go one by one, and something else keeps their index. Before, a build had 45 tables in the world and work memory another 6. They had no entities, no queries and no states, so the world did nothing for them but hold them.

- **What has an identity is an entity, and what searches walk is a row.** Others refer to a polygon, a tile, a search or an agent, and it can have states and relations. A link or a corner is only ever reached by its index, so it is a row of a table that the world has as a trait: `trait([{ x: u16(0), y: u16(0) }])`.
- **An entity holds its own data, except for what queries read at every step.** What a query returns for a polygon is its entity, and that is what an agent keeps in its path. The entity is spawned and destroyed with its tile, so it isn't valid for what replaces it. A tile holds its position, its source and where its rows are, and an off-mesh connection holds all of its data. A search jumps from one polygon to the next, and reading a value by entity there takes about 1.5 ns where a column takes 0.3 ns. With only the flags and the links of a node read from its entity, path searches took 1.2 to 1.55 times as long. So all of a node is in the table `Nodes`, and the bounds of a tile are in `Tiles`, where a box query took 3 to 12% longer with them on the entity. Rows stay where they are and are used again ([`nav-mesh/rows.ts`](src/nav-mesh/rows.ts)), so a link can have the row of the polygon it leads to.
- **Columns that are used together are one table.** A node has one row with its area, flags, links, corners and height detail, where it had a row in each of five tables. Two tables stay apart when their rows mean different things, like `Links` and `Points`, or when different domains write them.
- **A query looks up a row once, where it starts.** `world.has(ref) ? ref.get(Node)?.row : -1` takes about 20 ns. After that it follows links from row to row. The string pull has a list of entities, and finds the link that leads to the next one instead of looking up each of them.
- **The state holds its data.** Only `Crossing` has a start, an end and a time. Only `Waiting` has a search, and leaving that state gives the search back, also when the agent is destroyed.
- **Tables are read from the world, once per call.** A query, an action or a system takes the `World` and reads the columns it uses with `world.get(Nodes)!.columns`. A helper that runs for every row takes the columns as parameters, typed `ColumnsOf<typeof Nodes>`. No object holds the tables, and no trait holds the world. A column object stays live as its table grows. See [World trait lookups](#world-trait-lookups) for what this costs.
- **Not in traits**: all of a build; what a query returns, which is a plain object of the caller, also when the caller is the crowd; `TileData`, which is what a file with a tile would have; and the work memory of a function. That memory is shared by every world, which is safe because nothing reads it after the call that filled it.
- **Plain rows are typed arrays by name.** `createRows({ min: u16, neighbours: [i32, 4] })` has `count` and `columns`, and `resize` sets how many there are. A step takes the data it reads and writes as parameters, so its signature says what it depends on.
- **A query never spawns or adds a trait.** Inside a walk, Koota waits with both until the walk ends. So a world has the memory for queries from the start. Koota doesn't wait with making a table larger, so a query does that itself when there are more nodes or links than before, [before it reads any array](src/query/memory.ts). The path searches of a crowd change the state of their agent, so they run in loops over `query(...).toArray()`.

### Entities as references, measured

Against the version before, where a reference was the row and a sequence number:

| | time |
| --- | ---: |
| building a nav mesh | the same. The last step takes 1.23x as long in `world`, which is less than 1% of the build |
| searching a path, finding the nearest polygon, picking random points | within 5%, except 1.07x for a random point around a circle in `world` |
| `findStraightPath` | 0.88x in `world`, 1.09x in `nav-test` |
| queries that take less than 0.2 µs, like `raycast` and `getClosestPointOnPoly` | 1.1–1.4x: one lookup is 20 ns |
| crowds | 1.02x to 1.11x: every agent checks up to 26 polygons in every update |
| replacing a tile | 1.16x: 28 µs instead of 24 |

All of it in the queries and crowds is the lookup. With an array from entity to row instead, crowds and `raycast` take 0.99–1.01x.

A reference isn't valid forever: an entity has 8 bits to tell how often its number was used. **After the same tile was replaced 256 times, a reference from before is valid again.** Before, there were 20 bits. Agents check their path in every update, so this is only a risk for references that an app keeps for a long time.

### Relations, identifiers and machines, measured

| instead of | cost | used? |
| --- | --- | --- |
| **`PartOf` relation**, not a column with the owner | 2% of the last step of a build: allocating a node takes 16 ns instead of 5. Nothing measurable in a whole build, a crowd or a query. It was 17–22% of that step until Koota compiled `entity.add(PartOf(tile))` and packed its tables by entity | yes |
| **Links as a relation**, not rows of a table | 66 ns per link while searching instead of 2.8 (5.2 with Koota's own lists). A pair can only exist once, so of 1684 links in a scene with 20 off-mesh connections, 34 would be lost | no |
| **The polygons of a tile with `query(PartOf(tile))`**, not a range of rows | made a random point 18x slower. The query has no order, and the order counts here | no, `TileNodes` |
| **`TileAt` identifier**, not a hash table | 32 ns to find the tiles under a box instead of 14. A JavaScript `Map` takes 22 | yes |
| **Machines**, not numbers in a column | 51 ns to enter a state instead of 3.5. Walking over agents in a state takes 1.9 ns per agent instead of 6.0 | yes |

`PartOf` is a relation again. It was one until the [comparison with WebAssembly](#can-koota-win-everywhere), where it was the largest part of the one step that Rust did three times as fast, and a column after that. Two changes in Koota that came out of this brought it back. [#532](https://github.com/pmndrs/koota/pull/532) compiles `entity.add(PartOf(tile))` to a function of its own, and [#535](https://github.com/pmndrs/koota/pull/535) keeps Koota's tables by entity packed, which V8 had turned into hash tables at high entity ids.

What is left are 27 µs for the 2,413 polygons of `world`, measured by writing each part into the loop by hand:

| part of adding a pair | µs | per polygon |
| --- | ---: | ---: |
| the pair itself: its slot, and the bit that `has` and queries read | 9 | 3.7 ns |
| three counters, which queries read to see changes | 3 | 1.2 ns |
| the checks of every `entity.add`: the world isn't in the middle of a change, nobody follows the relation, the target is alive | 12 | 5.1 ns |
| the way through the compiled function | 3 | 1.2 ns |

The first two are what a relation is. The checks are the same for every polygon of a tile, but an `entity.add` can be called from anywhere, so only code that adds many pairs at once could make them once. All 96,516 adds of a run take the short path of #532, and V8 inlines it into the loop.

Crowds take the same time with the machines, although changing state costs more: agents change state rarely, and every step only walks over the ones it is for.

### Layout

Fields of a trait are separate arrays, and a tuple is one array. That is a choice to make for every trait:

- A walk over a few fields of all rows is fastest with separate fields.
- **Code that jumps around and reads a whole row needs them next to each other.** With the four numbers of a bounding volume as fields, `queryPolygons` took 228 ns, and as a tuple 172. The Rust port has a struct there.

## How the source becomes fast

A [build](src/generate/build-tile.ts) calls steps in order. Each step takes the rows it reads and sizes the ones it writes. For example, [`erodeWalkableArea`](src/compact-heightfield/steps.ts) reads the current span count and passes the arrays to a function that measures distance from obstacles.

**A step is wrapped in [`step()`](src/shared/step.ts), so that V8 compiles it by itself.** V8 copies a small function into its caller. The function that builds a tile runs once per tile, which is too rare for V8's optimizing compiler, so a loop that was copied into it stayed in the quick compiler's code: the filter for low ceilings took 4.5 ns per span instead of 0.7, and tiled builds 4 to 14% longer. Koota's `system()` had the same effect without anyone knowing, because every system is called from one place in Koota that V8 can't copy through. `step()` is that one place for plain functions.

Queries and crowd systems pass the nav mesh to ordinary functions. A function can follow links or visit neighbouring cells by index. It reads the arrays it needs for that call.

### [Build optimizations](vite.config.ts)

- **The Koota optimizer** compiles queries, walks, reads and spawning.
- **[`wrap-indices`](vite/wrap-indices.ts)** makes integers of indices, and of parameters with the type [`int`](src/shared/integers.ts).
- **[`inline-constants`](vite/inline-constants.ts) and [`constant-functions`](vite/constant-functions.ts)** let V8 treat numbers and functions of a module as constants.
- **[`unplugin-inline-functions`](https://www.npmjs.com/package/unplugin-inline-functions)** puts functions marked `/* @inline */` into their callers.

### Source optimizations

- **Reserve space before reading the arrays.** When the size is unknown, [`reserve`](src/shared/tables.ts) at least doubles the table. [Rasterization](src/heightfield/rasterize-triangles.ts) reserves enough slots for a row, then reads the current span array.
- **Don't shrink a table that is about to grow again.** Rows that come back get their defaults, so making the arrays for scratch data exact cost 3–7% in two steps.
- **Look up tables outside the inner loop.** A filter can use the same columns for every cell in a row.
- **Avoid branches that are hard to predict.** Where the outcome looks random, the comparisons are combined as numbers: `+(t >= 0) & +(t <= 1)`.
- **Visit spans in order.** The [distance passes](src/compact-heightfield/distances.ts) skip the missing neighbour at index zero and stop at the active span count. Scratch space can be larger.
- **Put loops that search in a loop of their own, without calls.**
- **Write the four directions out.** A small array of offsets in a hot loop (`OFFSETS[direction]`) costs a check of its kind and its length every time.
- **Keep hot functions small enough for V8 to inline**, and move their rare case to a function of its own. A function that isn't inlined gets its 64-bit floats as objects on the heap.
- **A loop for a few elements, not `fill`, `copyWithin` or `subarray`.** The first two cost about 12 ns per call whatever the size, and `subarray` makes an object.
- **One buffer for the arrays of a tile.** Making a typed array costs more than filling a small one. A tile had about fifteen.
- **Read a value once when the loop writes to another array.** V8 can't tell that two typed arrays don't share memory, so it reads `starts[poly + 1]` again after every write.
- **Write small helpers into large functions at build time.** V8 stops inlining when the caller is large, and a call makes an object of every 64-bit float that it passes. For the helper that compares two points in the string pull, that was 15% of a crowd update.
- **Do in one pass what two passes did.** Finding the spans at a border is part of the first pass that spreads distances, and removing what is too close to a wall is part of the last.
- **Distances are 64-bit floats while they spread.** V8 has one instruction for the smaller of two of those, and a branch or three instructions for integers. This made that step 7–14% faster. Rust stays with 16-bit integers, which are its fastest.

### Workarounds that are gone

Some of these changes came from [improvements in Koota](#what-koota-could-do-better). The cost of removing the loop cache is [measured below](#loops-over-spans).

| instead of | now |
| --- | --- |
| `.select(...)` in nine walks, to leave out the states they filter by | the states are part of the query, and that's it |
| a second walk over `Walking` agents to mark them | `agent.has(Walking)` in the first one |
| a sort, a check whether it is needed and a binary search to number the agents | `query(...).sortBy(AgentOrder, byOrder)`, which only sorts again when an agent was added or removed |
| an array of objects to attach connections in order | the same with `OffMeshConnection` |
| rows of a table for the agents that look for a path, and an array of row numbers to sort them | `query(Target, Waiting).toArray().sort(byTurn)` |
| `agent.has(State)` as the last condition, because it was the slow one | wherever it reads best |
| copies of the default filter and of an empty path in the traits | `trait(createFilter)` and `path: createRefList` |
| a column with the entity of a node's tile | the relation `PartOf`, see [above](#relations-identifiers-and-machines-measured) |
| an entity for every span, corner and triangle | a row of a table that the world owns |
| `ChunkyTriMesh` and `PolyMeshDetail`, and counts in three other traits, for how many rows are in use | `count` of the table |
| `growingColumns`, which kept the columns of a table while rows were added to it | `resize(count + 1)` |
| `setStorage('table')` on 36 traits | nothing. Koota keeps a trait in tables unless entities keep gaining and losing it, and a query that called `tables()` holds its traits there |
| references made of a row and a sequence number, and a `TileHistory` for each place that had a tile | the entity of the polygon |
| entities that were never destroyed, so that their row stayed the same, with a first one to get the columns | entities that come and go, and a table that the world owns |
| the state `Unused` for searches that wait for the next path | a search is destroyed, and its rows are used again |
| cached functions for each world's arrays and checks to rebuild them after growth | build systems and ordinary functions that read the current columns |

## Benchmarks

```sh
node koota/bench/run.mjs [filter] [--json results.json] [--repeat times] [--quick] [--wasm]
```

This runs navcat, Rust with and without SIMD, and this port one after the other, and compares checksums of the results. `--wasm` adds the Rust port [as WebAssembly](#rust-as-webassembly). `--repeat` does that several times and keeps the fastest. With `NAVCAT_REUSE=1`, Rust builds in memory that it used before, like this port does in a world that had a nav mesh. `FRESH=1` gives each solo or tiled generation benchmark a new world per build.

Measured on an Apple M4 Pro with Node 24.14, on one thread, with nothing else running. All versions ran in turns, each group of benchmarks in a process of its own, and the tables have the fastest of five. `nav-test` is the small mesh of the examples. `world` is a generated one of 100 by 100 m with 300 boxes.

Building `world` takes **1.28x** as long as in Rust (1.33x in tiles), and the small `nav-test` 1.45x. On average (geometric mean), crowds take 1.43x and queries 1.75x as long. This port is 4.5x faster than navcat, over the original 68 benchmarks.

Rust itself, [as WebAssembly in the same V8](#rust-as-webassembly), takes 1.23x as long as native for `world`, 1.40x for `nav-test`, 1.32x for crowds and 1.39x for queries.

**The version of 27 December was faster in these benchmarks.** Its bundle was run again next to the current one, which takes 1.30x as long for queries, 1.14x for crowds and 1.17x to build `world`. For queries, nearly all of that is the plugin that wrote [copies of each loop](#loops-over-spans): without it they take 1.24x as long. References that are entities add 4%, and reading `NavMesh` as a trait 1%. In crowds the references are the larger part, with 8%. That lead [didn't last](#copies-and-growing-tables) once the tables of a nav mesh grew while it was in use.

### Editing a tiled mesh

`node koota/bench/run.mjs edit/world --repeat 2` compares a full rebuild with updating two of 121 tiles. Each run raises a box by 0.9 m and puts it back, checks the link counts in both directions and reports time per edit. Both paths always reuse one Koota world or one Rust workspace on one thread. The original TypeScript generator supplies the full rebuild baseline only.

| Time per edit in `world` | Full rebuild | Incremental |
| --- | ---: | ---: |
| Koota | 87.2 ms | 1.75 ms |
| Rust | 65.1 ms | 1.26 ms |
| Rust without SIMD | 64.6 ms | 1.27 ms |
| Rust as WebAssembly | 82.5 ms | 1.68 ms |

The saving depends on how many tiles an edit touches. The initial build still has to generate the whole mesh.

Both ports also use the last watershed queue to finish assigning regions. The solo build of `world` had 508 spans left to check out of 555,730. In three runs with reused memory, the median time for the entire watershed step went from 18.0 to 16.8 ms in Koota and from 13.4 to 12.6 ms in Rust.

### Generating

`world`:

| step | navcat | Rust | Rust, memory reused | Rust as WebAssembly | Koota | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| mark walkable triangles | 210 µs | 8.04 µs | 8.08 µs | 8.96 µs | 13.6 µs | 1.69x | 1.11x |
| rasterize triangles | 51.4 ms | 15.9 ms | 15.2 ms | 19.8 ms | 14.4 ms | 0.91x | 1.24x |
| filter spans | 37.3 ms | 9.7 ms | 9.72 ms | 16.7 ms | 14.3 ms | 1.47x | 1.73x |
| build compact heightfield | 26.3 ms | 4.84 ms | 4.76 ms | 5.01 ms | 7.03 ms | 1.45x | 1.03x |
| erode walkable area | 23.8 ms | 1.77 ms | 1.74 ms | 2.06 ms | 3.01 ms | 1.70x | 1.17x |
| regions: monotone | 20.7 ms | 4.54 ms | 4.52 ms | 4.51 ms | 6.02 ms | 1.33x | 0.99x |
| regions: layers | 36 ms | 4.1 ms | 4.09 ms | 6.97 ms | 6.45 ms | 1.57x | 1.70x |
| build distance field | 43.4 ms | 3.16 ms | 3.16 ms | 3.53 ms | 4.73 ms | 1.50x | 1.12x |
| regions: watershed | 116 ms | 11.6 ms | 11.5 ms | 12.9 ms | 14.9 ms | 1.28x | 1.11x |
| build contours | 129 ms | 2.23 ms | 2.22 ms | 2.71 ms | 3.04 ms | 1.36x | 1.22x |
| build poly mesh | 10.5 ms | 1.24 ms | 1.24 ms | 1.36 ms | 1.6 ms | 1.30x | 1.10x |
| build detail mesh | 86 ms | 7.19 ms | 7.22 ms | 8.25 ms | 11.2 ms | 1.56x | 1.15x |
| build and add tile | 3.19 ms | 544 µs | 544 µs | 753 µs | 1.14 ms | 2.10x | 1.38x |
| **solo** | 561 ms | 58.6 ms | 57.5 ms | 71.9 ms | 74.7 ms | 1.28x | 1.23x |
| **solo**, new world every time | | 58.6 ms | | | 117 ms | 1.99x | |
| **tiled** | 391 ms | 66.4 ms | 65.3 ms | 83.7 ms | 88.4 ms | 1.33x | 1.26x |
| **tiled**, new world every time | | 66.4 ms | | | 90.5 ms | 1.36x | |

`nav-test`:

| step | navcat | Rust | Rust, memory reused | Rust as WebAssembly | Koota | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| mark walkable triangles | 88.8 µs | 4.62 µs | 4.67 µs | 4.5 µs | 6.33 µs | 1.37x | 0.97x |
| rasterize triangles | 1.96 ms | 762 µs | 763 µs | 1.17 ms | 1.02 ms | 1.34x | 1.54x |
| filter spans | 598 µs | 168 µs | 168 µs | 266 µs | 255 µs | 1.52x | 1.58x |
| build compact heightfield | 437 µs | 82.2 µs | 80.6 µs | 93.8 µs | 133 µs | 1.61x | 1.14x |
| erode walkable area | 407 µs | 30.5 µs | 30.3 µs | 33.9 µs | 48.8 µs | 1.60x | 1.11x |
| regions: monotone | 328 µs | 87.4 µs | 84 µs | 86.1 µs | 108 µs | 1.24x | 0.99x |
| regions: layers | 638 µs | 73.6 µs | 73.3 µs | 121 µs | 116 µs | 1.58x | 1.64x |
| build distance field | 621 µs | 46 µs | 45.4 µs | 52.1 µs | 69.9 µs | 1.52x | 1.13x |
| regions: watershed | 838 µs | 164 µs | 162 µs | 179 µs | 218 µs | 1.33x | 1.09x |
| build contours | 444 µs | 53.7 µs | 53.2 µs | 68.6 µs | 74.9 µs | 1.40x | 1.28x |
| build poly mesh | 593 µs | 66.8 µs | 66.5 µs | 74.2 µs | 82.7 µs | 1.24x | 1.11x |
| build detail mesh | 693 µs | 107 µs | 106 µs | 124 µs | 186 µs | 1.74x | 1.16x |
| build and add tile | 114 µs | 24 µs | 23.5 µs | 32.2 µs | 53.9 µs | 2.25x | 1.34x |
| **solo** | 6.71 ms | 1.47 ms | 1.5 ms | 2.06 ms | 2.13 ms | 1.45x | 1.40x |
| **solo**, new world every time | | 1.47 ms | | | 3.12 ms | 2.12x | |
| **tiled** | 8.71 ms | 1.87 ms | 1.87 ms | 2.65 ms | 2.77 ms | 1.48x | 1.42x |
| **tiled**, new world every time | | 1.87 ms | | | 3.58 ms | 1.91x | |

- **A new world takes longer.** A solo build takes 117 ms on `world` and 3.12 ms on `nav-test`. Creating a world includes allocating and filling new arrays.
- **Splitting the nav mesh into traits** shows in "build and add tile". For `world` it took 1.36 ms with a class and 2.26 ms as traits with a relation per polygon. It takes 1.14 ms now, see [below](#can-koota-win-everywhere).

### Tables as records, measured

[#548](https://github.com/pmndrs/koota/pull/548) lets a trait own a table. Before, a span was an entity with one trait, only to have a row. The version with entities takes as long on the canary as on the build with #548, so all of the difference is the tables:

| | entities | tables as records | |
| --- | ---: | ---: | ---: |
| first build in a new process, `world` | 298 ms | 173 ms | 0.58x |
| first build in a new process, `world` in tiles | 211 ms | 188 ms | 0.89x |
| first build in a new process, `nav-test` | 64.5 ms | 46.0 ms | 0.71x |
| first build in a new process, `nav-test` in tiles | 66.7 ms | 56.2 ms | 0.84x |
| new world every time, `world` | 184 ms | 91 ms | 0.49x |
| new world every time, `world` in tiles | 108 ms | 100 ms | 0.93x |
| new world every time, `nav-test` | 7.80 ms | 3.82 ms | 0.49x |
| new world every time, `nav-test` in tiles | 8.65 ms | 4.22 ms | 0.49x |
| in a world that had a nav mesh, `world` | 67.0 ms | 66.1 ms | 0.99x |
| memory of the process after `world` | 551 MB | 211 MB | 0.38x |

### Loops over spans

The earlier Vite plugin generated copies of each loop so V8 could specialize them for different arrays. Removing it reduced the unminified library from 1.15 MB to 465 kB. Removing the remaining TypeScript loop cache brought it to 447 kB.

These are median times for `world` on Node 24.14 across three runs per case, each in a separate process. Both builds used the Koota optimizer and kept the nav mesh in a registry. The earlier build cached functions for each world's arrays and processed spans in batches. The [systems version](https://github.com/krispya/navcat/commit/33639b60dc13dc002a921423da5e3d08654a4af4) walked the active spans directly.

| Build | Cached functions | Systems |
| --- | ---: | ---: |
| Solo, same world | 73.4 ms | 84.1 ms |
| Tiled, same world | 98.0 ms | 93.3 ms |
| Solo, new world each time | 95.7 ms | 121.4 ms |

The largest cost was building a single mesh in a fresh world. The tiled build was a little faster without the cache.

In separate runs across both scenes, queries took 1% more time and crowd updates took 4% less time (geometric means over 34 queries and four crowd cases). This is only the cost of the cache. The plugin's copies were already gone from both builds, and removing them is what slowed the queries down. All 68 benchmark checksums matched the previous build.

In an earlier experiment, capturing the row count along with the arrays barely changed the timings. Reading the count at the start of a pass also lets the same code handle a smaller table.

An experiment with [Koota #549](https://github.com/pmndrs/koota/pull/549) also specialized loops at runtime. Its threshold of 2<sup>24</sup> iterations over the same arrays took dozens of builds to reach on `world`.

### Copies and growing tables

V8 compiles a function for the exact arrays it closes over, but only while there is one closure of it. The plugin wrote four copies of each loop, so the first four sets of arrays each had their own. A typed array can't grow, so Koota replaces it with one twice as large when a table is full, and that takes the next copy. After the fourth, all of them share general code.

Nine queries on the tiled `world`, with the same Koota for both (geometric means, fastest of five processes):

| Nav mesh | With copies | Current |
| --- | ---: | ---: |
| loaded, then queried | 1.00x | 1.22x |
| queried while its 121 tiles load, which replaced arrays 18 times | 1.40x | 1.25x |
| queried after six other worlds | 1.39x | 1.24x |

The current functions read the arrays in every call, so it makes little difference to them how often a table grew. One query is an exception: `getWallSegments` takes 78 ns and not 62 when it was used while the tiles loaded. Growing the tables of a loaded mesh doesn't do that, and the cause is open.

### World trait lookups

The [`NavMesh` world trait](src/nav-mesh/traits.ts) replaced a registry that remembered the last world. Across 34 queries on Node 24.14, reading the trait took 6–8% more time overall (geometric mean across queries in two runs). Looking up each table separately throughout the algorithms took 3.5 times as long as using the registry. One shared view keeps the cost to a single lookup at each query entry point.

To estimate what a compiler could save, we tested specialized world reads in a local production bundle. For records stored as a whole, the generated code went straight to the record in the world's row when it could. It kept the standard getter as a fallback. Specializing just `world.get(NavMesh)` reduced the query gap from 8% to 5% in the same run.

A solo build of `world` made about 44,000 calls to `world.get` and three to `world.set`. Those counts exclude direct writes to columns. The following times are medians of three separate processes per build. The read and write prototype specialized world reads and routed writes directly to the world setter. A separate experiment skipped redundant zero fills on the first allocation of typed columns.

| Solo build of `world` | Reused world | Fresh world |
| --- | ---: | ---: |
| Current systems | 87.3 ms | 124.0 ms |
| Specialized reads and writes | 87.3 ms | 126.5 ms |
| Skip redundant zero fills | 86.4 ms | 125.3 ms |

Neither experiment recovered the time saved by caching loops. In a fresh world the largest extra costs were in watershed partitioning, tracing contours and building the polygon and detail meshes. Both experiments reproduced all 68 benchmark checksums.

On 30 December the view was removed, because an object that holds lookups and the world is not data. Now every function reads the tables it uses. All 445 reads in the bundle are compiled to direct calls, and one costs about 4.5 ns. Against the version with the view, queries take 1.74 times as long (1.2 to 3.2 times), an update of the crowd 1.30 times, and edits the same. A small query makes 15 to 35 reads, because every helper reads its own tables again.

Two changes closed most of that gap. Both were measured against the version with the view, and all results stayed the same.

| | Queries | Crowd update |
| --- | ---: | ---: |
| Every function reads its tables | 1.69 | 1.23 |
| With compiled reads of held records ([koota#570](https://github.com/pmndrs/koota/pull/570)) | 1.30 | 1.11 |
| Helpers for each row take their tables, Koota as installed | 1.34 | 1.07 |
| Both | 1.07 | 0.99 |
| Both, with one table for the nodes and tile data on the tile | 1.06 | 1.01 |

The first change is in Koota. A read of a record that a world holds by reference became a check at the call site, 0.9 ns where it was 6.3 ns. The second is in this port. A compiled read is about 50 bytes of bytecode, and V8 builds a function into its caller only below 460 bytes. With a few reads each, small helpers such as `canEnter`, `addVisit` and `trickleDown` grew past that limit and became calls. So a function that runs once per query reads its tables from the world, and a function that runs for every row takes them as parameters.

What remains is a fixed cost per query. Traits with a schema, such as the counts of rows in use, are still read with a call. `getPolyWallSegments` shows it most, at 40 ns where the view took 26 ns. The other tables with results in this file are from before these changes, and the installed Koota does not have the first change yet.

### Queries and crowds

| benchmark | navcat | Rust | Rust as WebAssembly | Koota | faster than navcat | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| query/nav-test/findPath across the mesh | 4.81 µs | 900 ns | 1.27 µs | 1.25 µs | 3.8x | 1.39x | 1.41x |
| query/nav-test/findPath short hops | 1.55 µs | 279 ns | 459 ns | 505 ns | 3.1x | 1.81x | 1.65x |
| query/nav-test/findNodePath across the mesh | 2.84 µs | 625 ns | 844 ns | 774 ns | 3.7x | 1.24x | 1.35x |
| query/nav-test/findNodePath with raycast shortcuts | 25.6 µs | 2.55 µs | 3.17 µs | 5.39 µs | 4.8x | 2.12x | 1.24x |
| query/nav-test/sliced search across the mesh | 4.95 µs | 653 ns | 913 ns | 1.09 µs | 4.6x | 1.66x | 1.40x |
| query/nav-test/findStraightPath | 936 ns | 81.2 ns | 115 ns | 147 ns | 6.4x | 1.81x | 1.42x |
| query/nav-test/findSmoothPath | 17.4 µs | 2.4 µs | 3.47 µs | 4.25 µs | 4.1x | 1.77x | 1.44x |
| query/nav-test/findNearestPoly within 1 m | 400 ns | 85.6 ns | 140 ns | 149 ns | 2.7x | 1.74x | 1.64x |
| query/nav-test/findNearestPoly within 5 m | 1.08 µs | 231 ns | 344 ns | 362 ns | 3.0x | 1.57x | 1.49x |
| query/nav-test/queryPolygons in a 4 m box | 333 ns | 70.6 ns | 112 ns | 146 ns | 2.3x | 2.07x | 1.59x |
| query/nav-test/getClosestPointOnPoly | 65.3 ns | 15.7 ns | 23.7 ns | 31.4 ns | 2.1x | 2.00x | 1.51x |
| query/nav-test/raycast | 150 ns | 21.2 ns | 27 ns | 39.2 ns | 3.8x | 1.85x | 1.27x |
| query/nav-test/moveAlongSurface | 438 ns | 79.7 ns | 116 ns | 177 ns | 2.5x | 2.22x | 1.46x |
| query/nav-test/findLocalNeighbourhood within 2 m | 2.37 µs | 461 ns | 735 ns | 718 ns | 3.3x | 1.56x | 1.60x |
| query/nav-test/getPolyWallSegments | 72.7 ns | 10.6 ns | 20.9 ns | 23.9 ns | 3.0x | 2.24x | 1.97x |
| query/nav-test/findRandomPoint | 8.4 µs | 189 ns | 234 ns | 485 ns | 17.3x | 2.56x | 1.23x |
| query/nav-test/findRandomPointAroundCircle 3 m | 4.26 µs | 288 ns | 395 ns | 647 ns | 6.6x | 2.25x | 1.37x |
| query/world/findPath across the mesh | 61.4 µs | 19.2 µs | 22.5 µs | 24.9 µs | 2.5x | 1.30x | 1.18x |
| query/world/findPath short hops | 8.07 µs | 1.44 µs | 1.92 µs | 1.81 µs | 4.5x | 1.26x | 1.33x |
| query/world/findNodePath across the mesh | 57.5 µs | 17.9 µs | 21 µs | 23.2 µs | 2.5x | 1.29x | 1.17x |
| query/world/findNodePath with raycast shortcuts | 240 µs | 50.1 µs | 55.6 µs | 75.3 µs | 3.2x | 1.50x | 1.11x |
| query/world/sliced search across the mesh | 103 µs | 18.5 µs | 21.7 µs | 25.2 µs | 4.1x | 1.36x | 1.18x |
| query/world/findStraightPath | 2.8 µs | 171 ns | 225 ns | 309 ns | 9.1x | 1.81x | 1.31x |
| query/world/findSmoothPath | 262 µs | 42.5 µs | 53.4 µs | 67.9 µs | 3.9x | 1.60x | 1.26x |
| query/world/findNearestPoly within 1 m | 436 ns | 99.6 ns | 145 ns | 152 ns | 2.9x | 1.53x | 1.46x |
| query/world/findNearestPoly within 5 m | 1.13 µs | 246 ns | 359 ns | 327 ns | 3.4x | 1.33x | 1.46x |
| query/world/queryPolygons in a 4 m box | 418 ns | 84.2 ns | 97.7 ns | 128 ns | 3.3x | 1.52x | 1.16x |
| query/world/getClosestPointOnPoly | 94.1 ns | 13.7 ns | 21.7 ns | 33.8 ns | 2.8x | 2.46x | 1.58x |
| query/world/raycast | 164 ns | 17.6 ns | 23.2 ns | 34.5 ns | 4.7x | 1.96x | 1.32x |
| query/world/moveAlongSurface | 351 ns | 40.5 ns | 60 ns | 91.5 ns | 3.8x | 2.26x | 1.48x |
| query/world/findLocalNeighbourhood within 2 m | 1.55 µs | 157 ns | 278 ns | 278 ns | 5.6x | 1.77x | 1.77x |
| query/world/getPolyWallSegments | 321 ns | 35.9 ns | 49.3 ns | 64.4 ns | 5.0x | 1.79x | 1.37x |
| query/world/findRandomPoint | 1.99 µs | 169 ns | 169 ns | 340 ns | 5.8x | 2.01x | 1.00x |
| query/world/findRandomPointAroundCircle 3 m | 2.81 µs | 152 ns | 209 ns | 338 ns | 8.3x | 2.23x | 1.38x |
| crowd/world, 100 agents | 697 µs | 117 µs | 152 µs | 191 µs | 3.7x | 1.63x | 1.30x |
| crowd/world, 1000 agents | 9.01 ms | 1.86 ms | 2.48 ms | 2.43 ms | 3.7x | 1.30x | 1.33x |
| crowd/world, 1000 agents, without obstacle avoidance | 4.81 ms | 709 µs | 883 µs | 1.12 ms | 4.3x | 1.58x | 1.24x |
| crowd/nav-test, 100 agents | 1.95 ms | 360 µs | 501 µs | 444 µs | 4.4x | 1.23x | 1.39x |

- Everything is measured after V8 had time to optimize it.

## Is it possible without Koota?

No. To find out what is Koota and what is V8, the steps up to the watershed were also written without Koota. All versions have the same results. This was measured before the [last round](#can-koota-win-everywhere), in which both ports got faster:

| the sum of the steps, relative to Rust | `world` | `nav-test` |
| --- | ---: | ---: |
| Rust | 1.00x | 1.00x |
| written by hand, with classes and typed arrays | 1.21–1.22x | 1.49–1.51x |
| written by hand, with plain tables | 1.22x | 1.52–1.56x |
| **Koota** | **1.20–1.23x** | **1.43x** |
| the Rust port as WebAssembly, in V8 | 1.36x | 1.51x |

So about 1.2x is what V8 gets out of these algorithms, and Koota adds 0–1% to that once its tables have their size. Even the code that LLVM made, as WebAssembly, isn't faster in V8: the [next part](#rust-as-webassembly) has that for all benchmarks. The rest of the gap is in the machine code. For the loop that spreads distances, V8's code was changed one step at a time towards what Rust has: the bounds checks were 14% of the gap, minimums without a conditional select 47%, and other checks and longer address calculations the rest.

## Rust as WebAssembly

Native Rust isn't what runs in a browser. So the benchmarks of the Rust port were also built as WebAssembly, from the same source with the same settings (`cargo bench --target wasm32-wasip1`), and run in the same V8 with `node:wasi`. The tables above have the faster of two builds for every benchmark: the plain one, and one with SIMD turned on (`-C target-feature=+simd128`) that went through `wasm-opt -O3`.

Times relative to native Rust, as geometric means where there are several benchmarks:

| | Koota | Rust as WebAssembly | with SIMD and `wasm-opt` |
| --- | ---: | ---: | ---: |
| build `world` | 1.28x | 1.25x | **1.23x** |
| build `world` in tiles | 1.33x | 1.31x | **1.26x** |
| build `nav-test` | 1.45x | 1.44x | **1.40x** |
| build `nav-test` in tiles | 1.48x | 1.46x | **1.42x** |
| the 13 steps of a build of `world` | 1.45x | 1.26x | **1.22x** |
| the 13 steps of a build of `nav-test` | 1.50x | 1.26x | **1.22x** |
| 4 crowds | 1.43x | 1.38x | **1.32x** |
| 34 queries | 1.75x | 1.41x | **1.39x** |

- **V8 costs Rust something too.** Compiled by LLVM and run by V8, the port takes 1.22–1.42x as long as native.
- **Rust in V8 builds a nav mesh about as fast as Koota.** Whole builds take 1.04x as long on Koota. Of the 13 steps, 3 are faster on Koota in both scenes: rasterizing (14.4 ms against 19.8 ms for `world`), filtering spans (14.3 ms against 16.7 ms) and layer regions (6.45 ms against 6.97 ms). The furthest behind are the last step, with 1.14 ms against 753 µs to make the entities of the nav mesh, and marking walkable triangles.
- **Crowds**: with the time on Koota first, world, 100 agents: 191 µs against 152 µs; world, 1000 agents: 2.43 ms against 2.48 ms; world, 1000 agents, without obstacle avoidance: 1.12 ms against 883 µs; nav-test, 100 agents: 444 µs against 501 µs.
- **Queries**: Koota is faster in 5 of 34 benchmarks, all of them searches or lookups over many polygons: `findNodePath` 774 ns against 844 ns and `findPath` 1.25 µs against 1.27 µs on `nav-test`, `findNearestPoly` within 5 m 327 ns against 359 ns on `world`. Short ones are behind: `raycast` 34.5 ns against 23.2 ns, `getClosestPointOnPoly` 33.8 ns against 21.7 ns, `findRandomPoint` 340 ns against 169 ns on `world`.
- **`wasm-opt` and SIMD** bring 1–5% in total, and most in crowds and filtering spans.
- **Not measured: getting in and out of WebAssembly.** The whole benchmark runs inside the module. An app in JavaScript that asks a module for a path also pays for the call and for copying the result, which this port doesn't have.
- WebAssembly has one thread here. Native Rust can build tiles on all cores, which isn't part of these numbers.

## Can Koota win everywhere?

Not everywhere. Against the faster of the two WebAssembly builds, this version is ahead in 13 of 68 benchmarks:

| | faster on Koota | Koota relative to WebAssembly |
| --- | ---: | ---: |
| whole builds | 0 of 4 | 1.04x |
| steps of a build of `world` | 3 of 13 | 1.19x |
| steps of a build of `nav-test` | 3 of 13 | 1.23x |
| crowds | 2 of 4 | 1.08x |
| queries | 5 of 34 | 1.27x |
| **all** | 13 of 68 | 1.22x |

The version of 27 December was ahead in 41, and in 19 before the round of work that this part describes. **The rest of this part is about that version**, with its times:

| | faster on Koota | Koota relative to WebAssembly |
| --- | ---: | ---: |
| whole builds | 4 of 4 | 0.90x |
| steps of a build of `world` | 8 of 13 | 0.94x |
| steps of a build of `nav-test` | 6 of 13 | 1.03x |
| crowds | 2 of 4 | 0.92x |
| queries | 21 of 34 | 0.96x |
| **all** | 41 of 68 | 0.97x |

Both ports do the same work in every benchmark. What made the TypeScript faster was tried in Rust too, and kept there when it was faster natively and as WebAssembly. That is why the Rust port is faster than it was too: 37 of the 68 benchmarks take at least 5% less time natively, and `findRandomPoint` on `nav-test` 48% less.

What it took here, largest first:

- **An earlier experiment with per-mesh query functions** cut 10–34% from most queries and 8–15% from crowd updates in that build. [The current comparison](#loops-over-spans) uses the same functions across worlds.
- **A cheaper relation for the tile of a polygon.** Adding and removing `PartOf` was 0.37 ms of the 2.26 ms of the tile step. The port used a column until Koota made the relation cheap enough, which is 0.03 ms now.
- **Helpers written into the string pull at build time**: `findStraightPath` from 207 to 110 ns, and 15% of a crowd update.
- **One lookup per step, not per item**, in the three mesh steps: 2–18%.
- **Branches that depend on the data** written as numbers, and the four directions written out, in regions, contours, the triangulator and the height patch: 10–40% per step.
- **Passes joined** in the distance field and erosion: 10% and 19%.
- **The data of an edge next to each other** where neighbours of polygons are found, like the struct that Rust has: 16% of that part.
- **A crowd update without objects**: the agents that wait for a path are rows of a table, not an array of objects. That part went from 112 to 92 µs with 1000 agents. The optimizer now reads fields of an entity fast enough that a list of agents takes the same time, so that is what the source has.

Found on the way, in Rust: its loop that clears eroded spans was a branch per span (3.41 to 2.11 ms as WebAssembly once it was a mask), `queryPolygons` waited for a select on every node of the tree (106 to 79 ns with branches), and the tree builder sorted 56-byte items (249 to 151 µs with an order array, which the TypeScript had).

### What is left

| behind in | Koota | WebAssembly | | why |
| --- | ---: | ---: | ---: | --- |
| query/world/findRandomPoint | 304 ns | 170 ns | 1.79x | V8: the callback and the filter are checked again for every polygon, and the state of the callback stays in memory |
| generate/nav-test/build and add tile | 54.4 µs | 32 µs | 1.70x | V8 for most of it: twelve bounds checks per pair in the sort of the tree builder, and a zeroed buffer per tile |
| generate/world/mark walkable triangles | 14.1 µs | 8.43 µs | 1.67x | V8: twelve bounds checks and three overflow checks per triangle, about 110 instructions |
| query/nav-test/findRandomPoint | 359 ns | 244 ns | 1.47x | V8: the callback and the filter are checked again for every polygon, and the state of the callback stays in memory |
| generate/world/build and add tile | 1.04 ms | 719 µs | 1.45x | V8 for most of it: twelve bounds checks per pair in the sort of the tree builder, and a zeroed buffer per tile |
| generate/nav-test/mark walkable triangles | 6.29 µs | 4.54 µs | 1.39x | V8: twelve bounds checks and three overflow checks per triangle, about 110 instructions |
| query/nav-test/findNodePath with raycast shortcuts | 3.99 µs | 3.17 µs | 1.26x | open: a ray cast per link, which V8 calls and Rust has inside the search |
| query/nav-test/findRandomPointAroundCircle 3 m | 442 ns | 391 ns | 1.13x | V8: the same callback, once per polygon |
| query/world/getClosestPointOnPoly | 23.9 ns | 21.5 ns | 1.11x | V8: the inlining budget with two worlds in one process. Alone it is ahead |
| generate/nav-test/erode walkable area | 37.1 µs | 33.6 µs | 1.10x | V8: no vector instructions for the loop that clears spans |
| query/world/queryPolygons in a 4 m box | 107 ns | 97.3 ns | 1.10x | Koota, about 7% of the query: finding the tiles under the box looks up an identifier (4.5%) and the row of each tile (about 2%). The list that `lookupAll` makes costs nothing measurable |
| generate/nav-test/build compact heightfield | 100 µs | 91.1 µs | 1.10x | V8: about ten checks per span in the search for neighbours |
| query/world/moveAlongSurface | 65.4 ns | 59.6 ns | 1.10x | open |
| query/world/raycast | 25 ns | 22.8 ns | 1.10x | V8: the inlining budget with two worlds in one process. Alone it is level |
| generate/nav-test/build distance field | 55.9 µs | 51.8 µs | 1.08x | V8: bounds checks on the four neighbours, and branches for selects |
| query/world/findNodePath with raycast shortcuts | 59.1 µs | 55.1 µs | 1.07x | open: a ray cast per link, which V8 calls and Rust has inside the search |
| query/nav-test/raycast | 29 ns | 27 ns | 1.07x | V8: bounds checks per corner |
| query/world/findRandomPointAroundCircle 3 m | 224 ns | 210 ns | 1.07x | V8: the same callback, once per polygon |
| query/nav-test/moveAlongSurface | 124 ns | 117 ns | 1.06x | open |
| generate/nav-test/build detail mesh | 130 µs | 123 µs | 1.05x | V8: 75–80 instructions per cell of a height patch, with eleven bounds checks |
| generate/nav-test/regions: monotone | 84.7 µs | 81.2 µs | 1.04x | V8: checks in the sweep over rows |
| generate/world/erode walkable area | 2.14 ms | 2.06 ms | 1.04x | V8: no vector instructions for the loop that clears spans |
| query/nav-test/queryPolygons in a 4 m box | 116 ns | 112 ns | 1.04x | Koota, about 7% of the query: finding the tiles under the box looks up an identifier (4.5%) and the row of each tile (about 2%). The list that `lookupAll` makes costs nothing measurable |
| generate/world/build distance field | 3.54 ms | 3.45 ms | 1.03x | V8: bounds checks on the four neighbours, and branches for selects |
| crowd/world, 100 agents | 155 µs | 151 µs | 1.02x | Koota, about 5% of an update, spread thin: about twenty walks, `has(State)` (0.6%), state changes. No part above 1% |
| crowd/world, 1000 agents, without obstacle avoidance | 899 µs | 879 µs | 1.02x | Koota, about 5% of an update, spread thin: walks, `has(State)`, state changes, adding and removing agents |
| generate/world/build compact heightfield | 4.89 ms | 4.83 ms | 1.01x | V8: about ten checks per span in the search for neighbours |

The reasons, by where they come from:

- **V8**
  - It checks every index, and doesn't drop a check because a loop proves it. The loops that are behind have 10–12 checks per item where the WebAssembly has about four.
  - It makes a branch where LLVM makes a select, and has no vector instructions for a loop.
  - It can't prove that a callback or an object stays the same while a loop runs, so it checks and reads them again for every item, even when the callback is inlined. `findRandomPoint` draws a random number for every polygon of a tile, about 140 per query, and its loop has about 80 instructions per polygon. About 20 of them check that `random` is still the same function and that its state is still an `Int32Array`, and the state of the generator is read from memory and written back. In Rust, the types say that nothing else can change the closure during the loop, so LLVM does all of this once, before the loop. The filter had the same problem, about 15 instructions to read its fields again. The query functions now take them out of the filter first, which made this query 7% faster on `nav-test` and 1% on `world`. Written that way by hand, with only this benchmark in the process, a query on `nav-test` goes from 426 to 351 ns without the checks of the callback, and to 311 ns with the state in a local. On `world` it goes from 335 to 257 and 211 ns. This loop reads columns by index, so none of it is Koota's.
  - A buffer is zeroed when it is made, and freed memory isn't used again before a collection. The 1.3 MB of a tile of `world` take 22 µs to make.
  - Its inlining has a budget per function. In the earlier build, two worlds in one process used two copies of the loops. The benchmark that called both ran out of budget. On `world`, `raycast` and `getClosestPointOnPoly` were level or ahead when run alone (22.8 and 19.4–20.7 ns).
- **Koota**, see [below](#what-koota-could-do-better): states in walks and `has(State)`, spawning and destroying, and finding the tiles at a position.
- **Open**: `moveAlongSurface`, and the search with ray cast shortcuts. That one runs the ray cast for every link, which V8 doesn't put into the search because of its size.

### Where the two ports differ

The work is the same, the way it is written isn't, where one form was slower in the other language:

- **Erosion**: clearing spans is a loop of its own in Rust, which LLVM turns into vector instructions. Here it is part of the last pass.
- **Distance field**: native Rust skips spans at a border early. The WebAssembly build and this port don't.
- **Crowd avoidance**: Rust samples velocities in lanes for SIMD and tests walls with a branch. Here it is one sample at a time.
- **Sorting in the tree builder**: the stable sort of the standard library in Rust, a merge sort over two columns here.
- **Triangulator and contours**: tests without branches here (`isDiagonal`, `findEdge`), with them in Rust.
- **Tiles in use**: a number in a column here, an `Option` in Rust.

Both ports got two faster algorithms after these tables were measured, so they aren't in the numbers. The triangulator skips two of the three area calculations for most edges, which makes building the poly mesh in Rust 4 to 7% faster. The loop over waiting agents ends when the budget for path searches is used up, which changes nothing measurable. A counting sort for the grid of the crowd was tried and left out: the sort is 0.8% of an update with 1000 agents, and the faster one loses its lead once the crowd spreads out.

## What Koota could do better

Spawning many entities at once needed a function of its own here, `world.spawnMany`, as a local patch. It is gone:

- **A loop that only counts and spawns** the same traits with their defaults, `for (let i = rows; i < end; i++) world.spawn(...traits)`, now adds all of its entities at once ([#544](https://github.com/pmndrs/koota/pull/544), merged into canary). `koota/vite` finds the loop, and Koota decides when it runs whether the rows can be added together. The first builds of `nav-test` and `world` take as long as with `spawnMany`. With a loop that spawns one entity at a time they took 2.1 and 1.7 times as long. Koota still keeps three JavaScript lists per entity that grow one element at a time, so there is more to gain.

Found here and fixed in the pull request (commit 93b1140):

- **A bug**: in an optimized build, `entity.get(State)!` was `undefined` for a state of a machine. Its records are in a store of the world, and the compiled read only knew the shared one. The tests here didn't find it at first, because the plugin leaves code for servers alone, which is what Vitest makes. [`vite.config.ts`](vite.config.ts) turns that off for the tests.

Found in this round. Each got a pull request in Koota, and the version this port uses has all that are merged, #485 among them. The times are for the operation alone, in ns:

| what | before | after | pull request |
| --- | ---: | ---: | --- |
| Walk that asks for a state, per row (4.0 without the state) | 6.0 | 4.1 | [#516](https://github.com/pmndrs/koota/pull/516), merged into #485 |
| Three `entity.has(State)` in a walk, per row | 5.6 | 1.7 | [#517](https://github.com/pmndrs/koota/pull/517), merged into #485 |
| `world.lookupAll(identifier)` with two owners | 12.9 | 6.7 | [#518](https://github.com/pmndrs/koota/pull/518), merged into #485 |
| Spawn with two machines | 110 | 43 | [#519](https://github.com/pmndrs/koota/pull/519), merged into #485 |
| Destroy with two machines | 85 | 35 | [#521](https://github.com/pmndrs/koota/pull/521), merged into canary |
| Add a pair with two fields | 60 | 38 | [#522](https://github.com/pmndrs/koota/pull/522), merged into canary |
| `query(Trait).select(Row).get(entity)` | 39 | 11 | [#523](https://github.com/pmndrs/koota/pull/523), merged into #485 |
| Add a relation to many entities at once, per entity | 33 | 7.6 | [#524](https://github.com/pmndrs/koota/pull/524), merged into canary |
| Add and remove a pair in code that V8 hasn't fully optimized | 569 | 85 | [#525](https://github.com/pmndrs/koota/pull/525), merged into canary |
| Look up one of 30,000 number keys | 6.5 | 4.3 | [#526](https://github.com/pmndrs/koota/pull/526), closed: it made `world.lookup` too large to inline |
| `entity.get(Relation(target))!.field` | 47 | 7.0 | [#528](https://github.com/pmndrs/koota/pull/528), merged into #485 |
| Add and remove a pair of an exclusive relation, per entity | 46 | 13 | [#532](https://github.com/pmndrs/koota/pull/532), merged into canary |
| Move a pair to another target, per entity | 29 | 7.6 | [#532](https://github.com/pmndrs/koota/pull/532), merged into canary |
| `query(Trait).select(Row).get(entity)` once more, walking a table's entities in order: `Row` is the row as a number, and the table is its own term, `Table` | 3.7 | 1.1 | [#540](https://github.com/pmndrs/koota/pull/540), merged into canary |

With all of them, every benchmark here gives the same results. Removing an agent takes 93 ns instead of 187, and adding one 1.05 µs instead of 1.20. An update of the crowd gets 0 to 1.5% faster, and generating and queries don't change: this port already goes around most of these costs, with views and lists it keeps. They count for code that is written without that.

`unplugin-inline-functions` 0.8.0 ignored `/* @inline */` on a function that is imported by name: `@babel/traverse` marks every named import as not constant since 7.29.16, and the plugin stopped there. Fixed in [krispya/unplugin-inline-functions#21](https://github.com/krispya/unplugin-inline-functions/pull/21) and released as 0.9.0, which this port uses. The namespace imports that went around it are gone.

Built as a prototype, not in the version this port uses and without a pull request ([`koota-target-queries.patch`](vendor/koota-target-queries.patch), on top of the build before this one, #485 at 27bbc18 with canary f071bc5):

- **Queries by target read the relation's own list.** `query(ChildOf(parent))` keeps a list of its own today, and every pair that comes or goes has to update it. The relation already has a list of the sources of each target, so the query can read that one and only check whether it changed. In Koota's benchmarks moving a child between two parents takes 47 ns instead of 77, spawning and destroying a child 89 instead of 180, and the first query of a new parent 0.97 µs instead of 3.3. A trade in the inventory scenario is 68% faster and its whole frame 28 to 30%. The check costs 5 to 6 ns per walk, which shows when there are many walks over a few entities of many kinds: 3 to 4% in the worst one measured. Walks over the children of a parent go in the order of the relation's list.

Looked into and left as it is:

- **Store relations in tables.** The lists that Koota keeps per source take 1.2 ns per pair to walk, and flat columns 0.8 to 1.0. What took time was the way in through `entity.get`, which #528 compiles. The same pair twice would break what a pair is.
- **A layout for a trait.** `tables()` promises an array per field, so a second layout would break that. A tuple already is the other layout, and [#527](https://github.com/pmndrs/koota/pull/527) says in the docs when it is the better one.
- **Compile walks for the arrays of their table**, and more than four sets of loops for it. Knowing the arrays as constants takes a small walk of typed columns from 1.0 to 0.65 ns per row and a large one from 6.0 to 4.2, and does nothing for plain number columns. That is 2 to 4% of a crowd update at best, for code generated per table as the app runs.
