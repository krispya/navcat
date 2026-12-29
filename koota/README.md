# navcat on Koota

An experiment: [navcat](../README.md) rebuilt on [Koota](https://github.com/pmndrs/koota) and `math` tuples, with the algorithms of the [Rust port](../rust/README.md). It covers generating nav meshes, path queries and crowds. The question is how close idiomatic Koota gets to Rust, and what in Koota stands in the way.

Results are **bit-identical** to navcat and the Rust port. The tests compare digests of every value in the same 17 scenarios.

This port is unpublished. It uses the Koota canary in `vendor/` (1f86959) for [tables as records](https://github.com/pmndrs/koota/pull/548). See [what they bring](#tables-as-records-measured).

See [loops over spans](#loops-over-spans) for the current systems and their timings. Most other measurements are historical and used canary 9ff129e, when every span and corner was an entity. The new-world measurements used 1f86959.

## Usage

```ts
const world = createWorld();
generateSoloNavMesh(world, positions, indices, options);

// Results are written to an object that can be used again.
const path = createPath();
findPath(path, world, [1, 0, 1], [9, 0, 9], [1, 1, 1], createFilter());

const { createCrowd, addAgent, requestMoveTarget } = crowdActions(world);
createCrowd();
const agent = addAgent([1, 0, 1], { maxSpeed: 3 });
agent.add(Separation, ObstacleAvoidance);

const target = createNearestPoly();
findNearestPoly(target, world, [9, 0, 9], [1, 1, 1], createFilter());
requestMoveTarget(agent, target.ref, target.position);

updateCrowd(world, 1 / 60); // every frame
```

[`tests/usage.test.ts`](tests/usage.test.ts) has all of it.

### Updating a tiled nav mesh

Build once in a world, then pass the bounds of an edit to the same system.

```ts
generateTiledNavMesh(world, positions, indices, options);

// After moving geometry, include both the old and new positions of every affected triangle.
generateTiledNavMesh(world, positions, indices, options, changedBounds);
```

Pass the complete current geometry each time. `changedBounds` is a world-space box `[minX, minY, minZ, maxX, maxY, maxZ]`. The generator rebuilds the triangle index, then replaces only tiles whose padded bounds touch the box on the xz plane. A tile that becomes empty is removed. Polygons in untouched tiles keep their entities. Refresh any path that used a replaced polygon.

Omitting the box, changing the scene bounds or changing any build setting triggers a full build. See [the edit tests](tests/tiled-updates.test.ts).

## The data

There are no classes. Everything that outlives a call is in a trait, and a world has one nav mesh.

| what | how it is stored |
| --- | --- |
| a polygon or off-mesh connection that paths go through | an entity with `Node`, which has its row in the tables `Areas`, `NodeLinks`, `Polygons` and `Details` |
| the tile or off-mesh connection a node belongs to | the relation `PartOf`, from the node to the entity of its tile or connection |
| links, points, triangles, edges, bounding volumes | a table each, which a trait of the world owns, see [`nav-mesh/traits.ts`](src/nav-mesh/traits.ts) |
| a tile | an entity with `Tile`, which has its row in the tables `TilePositions`, `TileBounds`, `TileRows` and `TileSources` |
| the tiles at a position | the identifier `TileAt` |
| an off-mesh connection | an entity with the machine `Attachment`: `Detached` or `Attached` |
| a search that is spread out over time | an entity with `PathSearch` and the machine `SearchState`: `Ready`, `InProgress`, `Complete`, `Unreachable`, `Failed` |
| an agent | an entity with the machines `Locomotion` (`Walking`, `Crossing`, `OffNavMesh`) and `Navigation` (`Idle`, `Steered`, `Requested`, `Waiting`, `Following`, `Lost`) |
| the steps of a build: spans, regions, contours, meshes | a table per kind of element too, see [`generate/traits.ts`](src/generate/traits.ts) |
| the grid, counts, scratch lists | small traits of the world |

- **What has an identity is an entity, and everything else is a row.** Others refer to a polygon, a tile, a search or an agent, and it can have states and relations. A span or a corner is only ever reached by its index, so it is a row of a table that the world has as a trait: `trait([{ x: u16(0), y: u16(0) }])`. A step of a build adds the tables it fills and sets their size with `resize`, and `count` is how many there are.
- **An entity is the identity, and a row is only where its data is.** What a query returns for a polygon is its entity, and that is what an agent keeps in its path. The entity is spawned and destroyed with its tile, so it isn't valid for what replaces it. Its data is in tables of the world, because a query jumps from one polygon to the next and reads only some of it. Rows stay where they are and are used again ([`shared/rows.ts`](src/shared/rows.ts)), so a link can have the row of the polygon it leads to. Only the tables of the nav mesh and a query that is running have rows.
- **A query looks up a row once, where it starts.** `world.has(ref) ? ref.get(Node)?.row : -1` takes about 20 ns. After that it follows links from row to row. The string pull has a list of entities, and finds the link that leads to the next one instead of looking up each of them.
- **The state holds its data.** Only `Crossing` has a start, an end and a time. Only `Waiting` has a search, and leaving that state gives the search back, also when the agent is destroyed.
- **Queries share a view of the nav mesh.** The [`NavMesh` world trait](src/nav-mesh/traits.ts) holds the column objects for that world. Queries read it with `world.get(NavMesh)` and pass it to their helpers. Each column object stays live as its table grows. Resetting the world drops the view along with the tables.
- **Not in traits**: what a query returns, which is a plain object of the caller; `TileData`, which is what a file with a tile would have; and a few vectors that a function needs for a moment.
- **A query never spawns.** Inside a walk, Koota waits with new entities until the walk ends. So space for searches is made when the nav mesh changes. For the same reason, the path searches of a crowd, which change the state of their agent, run in loops over `query(...).toArray()`.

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

A [build](src/generate/nav-mesh.ts) calls Koota systems in order. Each system reads the tables it needs and sizes the ones it writes. For example, [`erodeWalkableArea`](src/generate/areas.ts) reads the current span count and passes the arrays to a function that measures distance from obstacles.

Queries and crowd systems pass the nav mesh to ordinary functions. A function can follow links or visit neighbouring cells by index. It reads the arrays it needs for that call.

### [Build optimizations](vite.config.ts)

- **The Koota optimizer** compiles queries, walks, reads and spawning.
- **[`wrap-indices`](vite/wrap-indices.ts)** makes integers of indices, and of parameters with the type [`int`](src/shared/integers.ts).
- **[`inline-constants`](vite/inline-constants.ts) and [`constant-functions`](vite/constant-functions.ts)** let V8 treat numbers and functions of a module as constants.
- **[`unplugin-inline-functions`](https://www.npmjs.com/package/unplugin-inline-functions)** puts functions marked `/* @inline */` into their callers.

### Source optimizations

- **Reserve space before reading the arrays.** When the size is unknown, [`reserve`](src/shared/tables.ts) at least doubles the table. [Rasterization](src/generate/rasterize-triangles.ts) reserves enough slots for a row, then reads the current span array.
- **Don't shrink a table that is about to grow again.** Rows that come back get their defaults, so making the arrays for scratch data exact cost 3–7% in two steps.
- **Look up tables outside the inner loop.** A filter can use the same columns for every cell in a row.
- **Avoid branches that are hard to predict.** Where the outcome looks random, the comparisons are combined as numbers: `+(t >= 0) & +(t <= 1)`.
- **Visit spans in order.** The [distance passes](src/generate/compact-heightfield.ts) skip the missing neighbour at index zero and stop at the active span count. Scratch space can be larger.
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

Measured on an Apple M4 Pro with Node 24.14, on one thread, with nothing else running. Koota, Rust and Rust as WebAssembly ran in turns. `nav-test` is the small mesh of the examples. `world` is a generated one of 100 by 100 m with 300 boxes.

Building `world` takes **1.06x** as long as in Rust (1.16x in tiles), and the small `nav-test` 1.32x. On average (geometric mean), crowds take 1.26x and queries 1.36x as long. This port is 5.6x faster than navcat, over the original 68 benchmarks.

Rust itself, [as WebAssembly in the same V8](#rust-as-webassembly), takes 1.29x as long as native for `world`, 1.40x for `nav-test`, 1.36x for crowds and 1.42x for queries.

### Editing a tiled mesh

`node koota/bench/run.mjs edit/world --repeat 2` compares a full rebuild with updating two of 121 tiles. Each run raises a box by 0.9 m and puts it back, checks the link counts in both directions and reports time per edit. Both paths always reuse one Koota world or one Rust workspace on one thread. The original TypeScript generator supplies the full rebuild baseline only.

| Time per edit in `world` | Full rebuild | Incremental |
| --- | ---: | ---: |
| Koota | 92.9 ms | 1.98 ms |
| Rust | 67.4 ms | 1.38 ms |
| Rust without SIMD | 68.7 ms | 1.41 ms |

The saving depends on how many tiles an edit touches. The initial build still has to generate the whole mesh.

Both ports also use the last watershed queue to finish assigning regions. The solo build of `world` had 508 spans left to check out of 555,730. In three runs with reused memory, the median time for the entire watershed step went from 18.0 to 16.8 ms in Koota and from 13.4 to 12.6 ms in Rust.

### Generating

`world`:

| step | navcat | Rust | Rust, memory reused | Rust as WebAssembly | Koota | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| mark walkable triangles | 201 µs | 6.91 µs | 7.19 µs | 8.43 µs | 14.1 µs | 2.04x | 1.22x |
| rasterize triangles | 51.2 ms | 13.8 ms | 13.2 ms | 19.3 ms | 13.2 ms | 1.00x | 1.46x |
| filter spans | 34.4 ms | 9.34 ms | 9.51 ms | 16.6 ms | 10.9 ms | 1.17x | 1.77x |
| build compact heightfield | 26.9 ms | 4.78 ms | 4.75 ms | 4.83 ms | 4.89 ms | 1.03x | 1.02x |
| erode walkable area | 23.7 ms | 1.76 ms | 1.76 ms | 2.06 ms | 2.14 ms | 1.22x | 1.17x |
| regions: monotone | 19.3 ms | 4.26 ms | 4.26 ms | 4.4 ms | 3.98 ms | 0.94x | 1.03x |
| regions: layers | 36 ms | 3.92 ms | 3.93 ms | 6.82 ms | 4.93 ms | 1.26x | 1.74x |
| build distance field | 41.3 ms | 3.04 ms | 3.06 ms | 3.45 ms | 3.54 ms | 1.17x | 1.14x |
| regions: watershed | 112 ms | 11.1 ms | 11.1 ms | 12.8 ms | 10.4 ms | 0.94x | 1.16x |
| build contours | 120 ms | 2.16 ms | 2.15 ms | 2.64 ms | 2.4 ms | 1.12x | 1.23x |
| build poly mesh | 10.1 ms | 1.21 ms | 1.23 ms | 1.42 ms | 1.21 ms | 1.00x | 1.17x |
| build detail mesh | 81.8 ms | 6.83 ms | 6.87 ms | 8 ms | 7.58 ms | 1.11x | 1.17x |
| build and add tile | 2.98 ms | 521 µs | 522 µs | 719 µs | 1.04 ms | 2.00x | 1.38x |
| **solo** | 546 ms | 55 ms | 54.6 ms | 70.3 ms | 58.1 ms | 1.06x | 1.29x |
| **solo**, new world every time | | 55 ms | | | 91 ms | 1.65x | |
| **tiled** | 379 ms | 62.9 ms | 62.1 ms | 81.5 ms | 71.8 ms | 1.16x | 1.31x |
| **tiled**, new world every time | | 62.9 ms | | | 100 ms | 1.60x | |

`nav-test`:

| step | navcat | Rust | Rust, memory reused | Rust as WebAssembly | Koota | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| mark walkable triangles | 88.5 µs | 4.67 µs | 4.62 µs | 4.54 µs | 6.29 µs | 1.36x | 0.98x |
| rasterize triangles | 1.92 ms | 746 µs | 748 µs | 1.14 ms | 1 ms | 1.35x | 1.52x |
| filter spans | 582 µs | 165 µs | 164 µs | 269 µs | 224 µs | 1.37x | 1.64x |
| build compact heightfield | 419 µs | 83.1 µs | 81.4 µs | 91.1 µs | 100 µs | 1.23x | 1.12x |
| erode walkable area | 403 µs | 31 µs | 30 µs | 33.6 µs | 37.1 µs | 1.24x | 1.12x |
| regions: monotone | 323 µs | 84.4 µs | 81.9 µs | 81.2 µs | 84.7 µs | 1.03x | 0.99x |
| regions: layers | 630 µs | 71.6 µs | 71.2 µs | 120 µs | 95.6 µs | 1.34x | 1.68x |
| build distance field | 619 µs | 45.8 µs | 45.6 µs | 51.8 µs | 55.9 µs | 1.23x | 1.13x |
| regions: watershed | 825 µs | 163 µs | 163 µs | 185 µs | 171 µs | 1.05x | 1.14x |
| build contours | 435 µs | 54 µs | 54.4 µs | 68.2 µs | 64.8 µs | 1.20x | 1.26x |
| build poly mesh | 581 µs | 66.2 µs | 67.6 µs | 77.2 µs | 68.2 µs | 1.03x | 1.17x |
| build detail mesh | 686 µs | 107 µs | 108 µs | 123 µs | 130 µs | 1.22x | 1.15x |
| build and add tile | 114 µs | 23.4 µs | 23.7 µs | 32 µs | 54.4 µs | 2.33x | 1.37x |
| **solo** | 6.63 ms | 1.49 ms | 1.45 ms | 2.03 ms | 1.91 ms | 1.32x | 1.40x |
| **solo**, new world every time | | 1.49 ms | | | 3.82 ms | 2.56x | |
| **tiled** | 8.47 ms | 1.86 ms | 1.86 ms | 2.59 ms | 2.53 ms | 1.36x | 1.39x |
| **tiled**, new world every time | | 1.86 ms | | | 4.22 ms | 2.27x | |

- **A new world took longer in this benchmark.** A solo build took 91 ms on `world` and 3.82 ms on `nav-test`. Creating a world includes allocating and filling new arrays.
- **Splitting the nav mesh into traits** shows in "build and add tile". For `world` it took 1.36 ms with a class and 2.26 ms as traits with a relation per polygon. It takes 1.04 ms now, see [below](#can-koota-win-everywhere).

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

In separate runs across both scenes, queries took 1% more time and crowd updates took 4% less time (geometric means over 34 queries and four crowd cases). All 68 benchmark checksums matched the previous build.

In an earlier experiment, capturing the row count along with the arrays barely changed the timings. Reading the count at the start of a pass also lets the same code handle a smaller table.

An experiment with [Koota #549](https://github.com/pmndrs/koota/pull/549) also specialized loops at runtime. Its threshold of 2<sup>24</sup> iterations over the same arrays took dozens of builds to reach on `world`.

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

### Queries and crowds

| benchmark | navcat | Rust | Rust as WebAssembly | Koota | faster than navcat | Koota relative to Rust | WebAssembly relative to Rust |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| query/nav-test/findPath across the mesh | 4.66 µs | 869 ns | 1.29 µs | 945 ns | 4.9x | 1.09x | 1.48x |
| query/nav-test/findPath short hops | 1.5 µs | 267 ns | 456 ns | 382 ns | 3.9x | 1.43x | 1.71x |
| query/nav-test/findNodePath across the mesh | 2.7 µs | 619 ns | 854 ns | 570 ns | 4.7x | 0.92x | 1.38x |
| query/nav-test/findNodePath with raycast shortcuts | 24.5 µs | 2.51 µs | 3.17 µs | 3.99 µs | 6.2x | 1.59x | 1.26x |
| query/nav-test/sliced search across the mesh | 4.83 µs | 645 ns | 916 ns | 849 ns | 5.7x | 1.32x | 1.42x |
| query/nav-test/findStraightPath | 922 ns | 79.9 ns | 124 ns | 111 ns | 8.3x | 1.39x | 1.56x |
| query/nav-test/findSmoothPath | 17.3 µs | 2.31 µs | 3.57 µs | 3.2 µs | 5.4x | 1.39x | 1.55x |
| query/nav-test/findNearestPoly within 1 m | 388 ns | 83.5 ns | 139 ns | 124 ns | 3.1x | 1.48x | 1.67x |
| query/nav-test/findNearestPoly within 5 m | 1.05 µs | 225 ns | 342 ns | 308 ns | 3.4x | 1.37x | 1.52x |
| query/nav-test/queryPolygons in a 4 m box | 328 ns | 76.6 ns | 112 ns | 116 ns | 2.8x | 1.52x | 1.46x |
| query/nav-test/getClosestPointOnPoly | 63.2 ns | 15.7 ns | 23 ns | 20.5 ns | 3.1x | 1.31x | 1.47x |
| query/nav-test/raycast | 157 ns | 21.2 ns | 27 ns | 29 ns | 5.4x | 1.37x | 1.27x |
| query/nav-test/moveAlongSurface | 429 ns | 79 ns | 117 ns | 124 ns | 3.5x | 1.57x | 1.48x |
| query/nav-test/findLocalNeighbourhood within 2 m | 2.34 µs | 455 ns | 743 ns | 556 ns | 4.2x | 1.22x | 1.63x |
| query/nav-test/getPolyWallSegments | 67.1 ns | 11.1 ns | 20.8 ns | 16.1 ns | 4.2x | 1.45x | 1.88x |
| query/nav-test/findRandomPoint | 8.64 µs | 191 ns | 244 ns | 359 ns | 24.0x | 1.88x | 1.27x |
| query/nav-test/findRandomPointAroundCircle 3 m | 4.17 µs | 286 ns | 391 ns | 442 ns | 9.4x | 1.54x | 1.37x |
| query/world/findPath across the mesh | 59.9 µs | 18.4 µs | 22.5 µs | 20 µs | 3.0x | 1.08x | 1.22x |
| query/world/findPath short hops | 7.87 µs | 1.36 µs | 1.95 µs | 1.57 µs | 5.0x | 1.16x | 1.43x |
| query/world/findNodePath across the mesh | 54.9 µs | 17.3 µs | 21.1 µs | 18.5 µs | 3.0x | 1.07x | 1.22x |
| query/world/findNodePath with raycast shortcuts | 232 µs | 49.3 µs | 55.1 µs | 59.1 µs | 3.9x | 1.20x | 1.12x |
| query/world/sliced search across the mesh | 101 µs | 17.8 µs | 21.6 µs | 20.7 µs | 4.9x | 1.17x | 1.22x |
| query/world/findStraightPath | 2.7 µs | 168 ns | 252 ns | 230 ns | 11.8x | 1.37x | 1.50x |
| query/world/findSmoothPath | 259 µs | 42.2 µs | 55.1 µs | 52.5 µs | 4.9x | 1.24x | 1.30x |
| query/world/findNearestPoly within 1 m | 419 ns | 99.4 ns | 148 ns | 127 ns | 3.3x | 1.28x | 1.49x |
| query/world/findNearestPoly within 5 m | 1.09 µs | 241 ns | 369 ns | 273 ns | 4.0x | 1.13x | 1.53x |
| query/world/queryPolygons in a 4 m box | 401 ns | 86.5 ns | 97.3 ns | 107 ns | 3.7x | 1.24x | 1.13x |
| query/world/getClosestPointOnPoly | 89.4 ns | 13.7 ns | 21.5 ns | 23.9 ns | 3.7x | 1.74x | 1.56x |
| query/world/raycast | 156 ns | 17.4 ns | 22.8 ns | 25 ns | 6.2x | 1.44x | 1.31x |
| query/world/moveAlongSurface | 339 ns | 39.6 ns | 59.6 ns | 65.4 ns | 5.2x | 1.65x | 1.51x |
| query/world/findLocalNeighbourhood within 2 m | 1.52 µs | 156 ns | 280 ns | 254 ns | 6.0x | 1.62x | 1.79x |
| query/world/getPolyWallSegments | 310 ns | 36.6 ns | 48.9 ns | 45.5 ns | 6.8x | 1.24x | 1.34x |
| query/world/findRandomPoint | 1.98 µs | 170 ns | 170 ns | 304 ns | 6.5x | 1.79x | 1.00x |
| query/world/findRandomPointAroundCircle 3 m | 2.76 µs | 150 ns | 210 ns | 224 ns | 12.3x | 1.49x | 1.40x |
| crowd/world, 100 agents | 698 µs | 114 µs | 151 µs | 155 µs | 4.5x | 1.36x | 1.33x |
| crowd/world, 1000 agents | 8.96 ms | 1.79 ms | 2.42 ms | 2.01 ms | 4.5x | 1.13x | 1.35x |
| crowd/world, 1000 agents, without obstacle avoidance | 4.85 ms | 684 µs | 879 µs | 899 µs | 5.4x | 1.31x | 1.29x |
| crowd/nav-test, 100 agents | 1.94 ms | 334 µs | 499 µs | 419 µs | 4.6x | 1.25x | 1.49x |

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
| build `world` | **1.06x** | 1.32x | 1.29x |
| build `world` in tiles | **1.16x** | 1.36x | 1.31x |
| build `nav-test` | **1.32x** | 1.45x | 1.40x |
| build `nav-test` in tiles | **1.36x** | 1.47x | 1.39x |
| the 13 steps of a build of `world` | **1.19x** | 1.32x | 1.27x |
| the 13 steps of a build of `nav-test` | 1.28x | 1.29x | **1.23x** |
| 4 crowds | **1.26x** | 1.39x | 1.36x |
| 34 queries | **1.36x** | 1.44x | 1.42x |

- **V8 costs Rust about as much as it costs Koota.** Compiled by LLVM and run by V8, the port takes 1.29–1.42x as long as native.
- **Koota builds a nav mesh faster than Rust does in V8.** Of the 13 steps, 8 are faster on Koota for `world` and 6 for `nav-test`, most of all rasterizing (13.2 ms against 19.3 ms), filtering spans (10.9 ms against 16.6 ms) and layer regions (4.93 ms against 6.82 ms). The last step is the furthest behind, with 1.04 ms against 719 µs to make the entities of the nav mesh.
- **Crowds**: with the time on Koota first, world, 100 agents: 155 µs against 151 µs; world, 1000 agents: 2.01 ms against 2.42 ms; world, 1000 agents, without obstacle avoidance: 899 µs against 879 µs; nav-test, 100 agents: 419 µs against 499 µs.
- **Queries**: Koota is faster in 21 of 34 benchmarks. Searches are faster on Koota: `findNodePath` 570 ns against 854 ns, `findStraightPath` 111 ns against 124 ns, `findLocalNeighbourhood` 556 ns against 743 ns on `nav-test`. Some short ones are slower: `raycast` 25 ns against 22.8 ns, `queryPolygons` 107 ns against 97.3 ns, `findRandomPoint` 304 ns against 170 ns on `world`.
- **`wasm-opt` and SIMD** bring 0–5% in total, and most in building contours.
- **Not measured: getting in and out of WebAssembly.** The whole benchmark runs inside the module. An app in JavaScript that asks a module for a path also pays for the call and for copying the result, which this port doesn't have.
- WebAssembly has one thread here. Native Rust can build tiles on all cores, which isn't part of these numbers.

## Can Koota win everywhere?

Not everywhere. Against the faster of the two WebAssembly builds, Koota is ahead in 41 of 68 benchmarks. Before the round of work that this part describes, it was ahead in 19.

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

Found in this round. Each got a pull request in Koota, and the build in `vendor/` has all that are merged, #485 among them. The times are for the operation alone, in ns:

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

Built as a prototype, not in the build in `vendor/` and without a pull request ([`koota-target-queries.patch`](vendor/koota-target-queries.patch), on top of the build before this one, #485 at 27bbc18 with canary f071bc5):

- **Queries by target read the relation's own list.** `query(ChildOf(parent))` keeps a list of its own today, and every pair that comes or goes has to update it. The relation already has a list of the sources of each target, so the query can read that one and only check whether it changed. In Koota's benchmarks moving a child between two parents takes 47 ns instead of 77, spawning and destroying a child 89 instead of 180, and the first query of a new parent 0.97 µs instead of 3.3. A trade in the inventory scenario is 68% faster and its whole frame 28 to 30%. The check costs 5 to 6 ns per walk, which shows when there are many walks over a few entities of many kinds: 3 to 4% in the worst one measured. Walks over the children of a parent go in the order of the relation's list.

Looked into and left as it is:

- **Store relations in tables.** The lists that Koota keeps per source take 1.2 ns per pair to walk, and flat columns 0.8 to 1.0. What took time was the way in through `entity.get`, which #528 compiles. The same pair twice would break what a pair is.
- **A layout for a trait.** `tables()` promises an array per field, so a second layout would break that. A tuple already is the other layout, and [#527](https://github.com/pmndrs/koota/pull/527) says in the docs when it is the better one.
- **Compile walks for the arrays of their table**, and more than four sets of loops for it. Knowing the arrays as constants takes a small walk of typed columns from 1.0 to 0.65 ns per row and a large one from 6.0 to 4.2, and does nothing for plain number columns. That is 2 to 4% of a crowd update at best, for code generated per table as the app runs.
