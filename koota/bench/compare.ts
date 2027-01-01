// The Koota side of the benchmarks in ../../rust/benches, see run.mjs.
//
// Everything is built in the same world again and again, like an app that builds its nav mesh again when the scene changes. With
// FRESH=1, every build gets a new world.

import type { World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { raiseBox } from '../../rust/benches/edit';
import { bench, MEASURE, median, only, print, quick, WARMUP } from '../../rust/benches/harness';
import { createBoxes, createRandom, loadNavTest, type Scene } from '../../rust/tests/parity/scenes';
import { ObstacleAvoidance, Separation } from '../src/avoidance/traits';
import { buildLogActions } from '../src/build-log/actions';
import { buildCompactHeightfield, erodeWalkableArea } from '../src/compact-heightfield/steps';
import { buildContours } from '../src/contours/steps';
import { crowdActions } from '../src/crowd/actions';
import { Motion } from '../src/crowd/traits';
import { buildPolyMeshDetail } from '../src/detail-mesh/steps';
import { generateActions } from '../src/generate/actions';
import { createBuild } from '../src/generate/build';
import { polyMeshDetailToTileDetail, polyMeshToTilePolys } from '../src/generate/mesh-to-tile';
import type { NavMeshOptions } from '../src/generate/traits';
import { calculateGridSize } from '../src/heightfield/grid';
import { rasterizeTriangles, resetHeightfield } from '../src/heightfield/rasterize';
import {
    filterLedgeSpans,
    filterLowHangingWalkableObstacles,
    filterWalkableLowHeightSpans,
    sortSpans,
} from '../src/heightfield/steps';
import { calculateMeshBounds, markWalkableTriangles } from '../src/input-mesh/triangles';
import { navMeshActions } from '../src/nav-mesh/actions';
import {
    createClosestPoint,
    createNearestPoly,
    findNearestPoly,
    getClosestPointOnPoly,
    queryPolygons,
} from '../src/nav-mesh/closest';
import { DEFAULT_FILTER } from '../src/nav-mesh/filter';
import { createTile } from '../src/nav-mesh/tile-data';
import { Nodes, NodesInUse } from '../src/nav-mesh/traits';
import { buildPolyMesh } from '../src/poly-mesh/steps';
import { queryActions } from '../src/query/actions';
import { createWallSegments, findLocalNeighbourhood, getWallSegments } from '../src/query/neighbourhood';
import { createNodePath, findNodePath } from '../src/query/node-path';
import { createPath, findPath, findSmoothPath } from '../src/query/path';
import { findRandomPoint, findRandomPointAroundCircle } from '../src/query/random';
import { createRaycastResult, raycast } from '../src/query/raycast';
import { createStraightPath, findStraightPath, type PathPoints } from '../src/query/straight-path';
import { createSurfaceMove, moveAlongSurface } from '../src/query/surface';
import { InProgress } from '../src/query/traits';
import { buildDistanceField, buildLayerRegions, buildRegions, buildRegionsMonotone } from '../src/regions/steps';
import { updateCrowd } from '../src/schedule';
import { createRefList } from '../src/shared/lists';
import { createWorld } from '../src/world';

const options: NavMeshOptions = {
    cellSize: 0.15,
    cellHeight: 0.15,
    walkableRadius: 0.1,
    walkableClimb: 0.5,
    walkableHeight: 0.25,
    walkableSlopeAngle: 45,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 0.9,
    detailSampleMaxError: 0.15,
};
const tiledOptions = { ...options, tileSize: 64 };

const isFresh = process.env.FRESH === '1';

/** Calls `build` with the world to build in. */
function buildIn<T>(kept: World, build: (world: World) => T): T {
    if (!isFresh) return build(kept);
    const world = createWorld();
    const result = build(world);
    world.destroy();
    return result;
}

/** Times every step of generating a nav mesh. */
const benchSteps = (scene: string, { positions, indices }: Scene) => {
    const name = `generate/${scene}/step/`;
    if (!name.startsWith(only) && !only.startsWith(name)) return;
    const o = options;
    const world = createWorld();
    const log = buildLogActions(world);
    const { heightfield, compact, partition, contourSet, polyMesh, detail } = createBuild();
    const { createNavMesh, addTile } = navMeshActions(world);
    const steps = new Map<string, number[]>();
    let check = 0;
    let runs = 0;
    const start = performance.now();
    while (runs < (quick ? 4 : 8) || performance.now() - start < (WARMUP + MEASURE) * 3) {
        // The first runs are for warming up.
        if (runs === 3 || (runs > 3 && performance.now() - start < WARMUP)) steps.clear();
        runs++;
        function time<T>(step: string, f: () => T): T {
            const stepStart = performance.now();
            const result = f();
            const ms = performance.now() - stepStart;
            const times = steps.get(step);
            if (times) times.push(ms);
            else steps.set(step, [ms]);
            return result;
        }
        log.clearLogs();
        const b = calculateMeshBounds([0, 0, 0, 0, 0, 0], positions, indices);
        const [w, h] = calculateGridSize(b, o.cellSize);
        const areas = new Uint8Array(indices.length / 3);
        time('mark walkable triangles', () => markWalkableTriangles(positions, indices, areas, 45));
        time('rasterize triangles', () => {
            resetHeightfield(heightfield, w, h, b, o.cellSize, o.cellHeight);
            rasterizeTriangles(log, heightfield, positions, indices, areas, 4);
        });
        time('filter spans', () => {
            sortSpans(heightfield);
            filterLowHangingWalkableObstacles(heightfield, 4);
            filterLedgeSpans(heightfield, 2, 4);
            filterWalkableLowHeightSpans(heightfield, 2);
        });
        time('build compact heightfield', () => buildCompactHeightfield(log, heightfield, compact, 2, 4));
        time('erode walkable area', () => erodeWalkableArea(compact, 1));
        time('regions: monotone', () => buildRegionsMonotone(log, compact, partition, 0, o.minRegionArea, o.mergeRegionArea));
        time('regions: layers', () => buildLayerRegions(log, compact, partition, 0, o.minRegionArea));
        time('build distance field', () => buildDistanceField(compact, partition));
        time('regions: watershed', () => buildRegions(log, compact, partition, 0, o.minRegionArea, o.mergeRegionArea));
        time('build contours', () =>
            buildContours(log, compact, partition, contourSet, o.maxSimplificationError, o.maxEdgeLength),
        );
        time('build poly mesh', () => buildPolyMesh(log, contourSet, polyMesh, o.maxVerticesPerPoly));
        time('build detail mesh', () =>
            buildPolyMeshDetail(log, compact, partition, polyMesh, detail, o.detailSampleDistance, o.detailSampleMaxError),
        );
        // Rust drops the nav mesh of the run before after its last step, so clearing it isn't part of this one either.
        createNavMesh([b[0], b[1], b[2]], b[3] - b[0], b[5] - b[2]);
        time('build and add tile', () => {
            const polys = polyMeshToTilePolys(polyMesh);
            createNavMesh([b[0], b[1], b[2]], b[3] - b[0], b[5] - b[2]);
            addTile(
                createTile({
                    x: 0,
                    y: 0,
                    layer: 0,
                    bounds: polyMesh.bounds,
                    polys,
                    detail: polyMeshDetailToTileDetail(detail, polys),
                    cellSize: o.cellSize,
                    cellHeight: o.cellHeight,
                    walkableHeight: o.walkableHeight,
                    walkableRadius: o.walkableRadius,
                    walkableClimb: o.walkableClimb,
                }),
            );
            check = world.get(NodesInUse)!.count * 1e6 + detail.detailVertices.count;
        });
    }
    for (const [step, times] of steps) print(name + step, median(times), check);
};

const countLinks = (world: World) => {
    const { links: range } = world.get(Nodes)!.columns;
    const nodes = world.get(NodesInUse)!.count;
    let count = 0;
    for (let i = 0; i < nodes; i++) count += range[i * 2 + 1];
    return count;
};

const benchGenerate = (name: string, scene: Scene) => {
    benchSteps(name, scene);
    const { positions, indices } = scene;
    const kept = createWorld();
    const solo = (world: World) => {
        generateActions(world).generateSoloNavMesh(positions, indices, options);
        return countLinks(world);
    };
    const tiled = (world: World) => {
        generateActions(world).generateTiledNavMesh(positions, indices, tiledOptions);
        return countLinks(world);
    };
    bench(`generate/${name}/solo`, 1, () => buildIn(kept, solo));
    bench(`generate/${name}/tiled`, 1, () => buildIn(kept, tiled));
    kept.destroy();
};

const BATCH = 128;

const benchQueries = (scene: string, getWorld: () => World) => {
    if (!`query/${scene}/`.startsWith(only) && !only.startsWith(`query/${scene}/`)) return;
    const world = getWorld();
    const add = (name: string, count: number, run: () => number) => bench(`query/${scene}/${name}`, count, run);
    const rand = createRandom(1234);
    const filter = DEFAULT_FILTER;
    const halfExtents: Vec3 = [1, 1, 1];
    const wide: Vec3 = [5, 5, 5];
    const random = () => {
        const point = createNearestPoly();
        findRandomPoint(point, world, filter, rand);
        return point;
    };
    function batch<T>(f: (i: number) => T): T[] {
        return Array.from({ length: BATCH }, (_, i) => f(i));
    }
    const far = batch(() => ({ a: random(), b: random() }));
    /** short hops, like following a leader */
    const near = batch(() => {
        const a = random();
        const p = a.position;
        const b: Vec3 = [p[0] + (rand() - 0.5) * 4, p[1], p[2] + (rand() - 0.5) * 4];
        return { a, b };
    });
    /** half of the points are off the mesh */
    const points = batch((i): Vec3 => {
        const p = random().position;
        return i % 2 ? [p[0] + (rand() - 0.5) * 3, p[1] + (rand() - 0.5), p[2] + (rand() - 0.5) * 3] : p;
    });
    // Every benchmark has a loop of its own. With one loop for all of them, V8 would call each query through a function that it
    // can't see into, which Rust doesn't do either: it compiles a helper like that again for every use.
    const end = (points: PathPoints) => points.length + points.positions[points.length * 3 - 3];

    const path = createPath();
    const nodePath = createNodePath();
    const straight = createStraightPath();
    const nearest = createNearestPoly();
    const polys = createRefList();
    const closest = createClosestPoint();
    const ray = createRaycastResult();
    const move = createSurfaceMove();
    const walls = createWallSegments();

    add('findPath across the mesh', BATCH, () => {
        let total = 0;
        for (let i = 0; i < far.length; i++) {
            const { a, b } = far[i];
            findPath(path, world, a.position, b.position, halfExtents, filter);
            total += end(path.points);
        }
        return total;
    });
    add('findPath short hops', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a, b } = near[i];
            findPath(path, world, a.position, b, halfExtents, filter);
            total += path.points.length;
        }
        return total;
    });
    add('findNodePath across the mesh', BATCH, () => {
        let total = 0;
        for (let i = 0; i < far.length; i++) {
            const { a, b } = far[i];
            findNodePath(nodePath, world, a.ref, b.ref, a.position, b.position, filter, 0);
            total += nodePath.nodes.length;
        }
        return total;
    });
    add('findNodePath with raycast shortcuts', BATCH, () => {
        let total = 0;
        for (let i = 0; i < far.length; i++) {
            const { a, b } = far[i];
            findNodePath(nodePath, world, a.ref, b.ref, a.position, b.position, filter, 5);
            total += nodePath.nodes.length;
        }
        return total;
    });
    add('sliced search across the mesh', BATCH, () => {
        const { takeSlicedSearch, startSlicedSearch, updateSlicedSearch, finishSlicedSearch, releaseSlicedSearch } =
            queryActions(world);
        const search = takeSlicedSearch();
        let total = 0;
        for (const { a, b } of far) {
            startSlicedSearch(search, a.ref, b.ref, a.position, b.position, filter);
            while (search.has(InProgress)) updateSlicedSearch(search, 50);
            finishSlicedSearch(nodePath, search);
            total += nodePath.nodes.length;
        }
        releaseSlicedSearch(search);
        return total;
    });
    const paths = far.map(({ a, b }) => {
        const path = createNodePath();
        findNodePath(path, world, a.ref, b.ref, a.position, b.position, filter);
        return { a, b, nodes: path.nodes };
    });
    add('findStraightPath', BATCH, () => {
        let total = 0;
        for (let i = 0; i < paths.length; i++) {
            const { a, b, nodes } = paths[i];
            findStraightPath(straight, world, a.position, b.position, nodes);
            total += end(straight.points);
        }
        return total;
    });
    const smooth = { stepSize: 0.5, slop: 0.01, maxPoints: 512 };
    add('findSmoothPath', BATCH, () => {
        let total = 0;
        for (let i = 0; i < far.length; i++) {
            const { a, b } = far[i];
            findSmoothPath(path, world, a.position, b.position, halfExtents, filter, smooth);
            total += end(path.points);
        }
        return total;
    });
    add('findNearestPoly within 1 m', BATCH, () => {
        let total = 0;
        for (let i = 0; i < points.length; i++) {
            findNearestPoly(nearest, world, points[i], halfExtents, filter);
            total += nearest.position[0];
        }
        return total;
    });
    add('findNearestPoly within 5 m', BATCH, () => {
        let total = 0;
        for (let i = 0; i < points.length; i++) {
            findNearestPoly(nearest, world, points[i], wide, filter);
            total += nearest.position[0];
        }
        return total;
    });
    const bounds: Box3 = [0, 0, 0, 0, 0, 0];
    add('queryPolygons in a 4 m box', BATCH, () => {
        let total = 0;
        for (let i = 0; i < points.length; i++) {
            const p = points[i];
            for (let axis = 0; axis < 3; axis++) {
                bounds[axis] = p[axis] - 2;
                bounds[axis + 3] = p[axis] + 2;
            }
            total += queryPolygons(polys, world, bounds, filter);
        }
        return total;
    });
    add('getClosestPointOnPoly', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a, b } = near[i];
            getClosestPointOnPoly(closest, world, a.ref, b);
            total += closest.position[1];
        }
        return total;
    });
    add('raycast', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a, b } = near[i];
            raycast(ray, world, a.ref, a.position, b, filter);
            total += Math.min(ray.t, 1) + ray.path.length;
        }
        return total;
    });
    add('moveAlongSurface', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a, b } = near[i];
            moveAlongSurface(move, world, a.ref, a.position, b, filter);
            total += move.position[0];
        }
        return total;
    });
    add('findLocalNeighbourhood within 2 m', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a } = near[i];
            findLocalNeighbourhood(polys, world, a.ref, a.position, 2, filter);
            total += polys.length;
        }
        return total;
    });
    add('getPolyWallSegments', BATCH, () => {
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            getWallSegments(walls, world, near[i].a.ref, filter, false);
            total += walls.length;
        }
        return total;
    });
    add('findRandomPoint', BATCH, () => {
        const random = createRandom(1);
        let total = 0;
        for (let i = 0; i < BATCH; i++) {
            findRandomPoint(nearest, world, filter, random);
            total += nearest.position[0];
        }
        return total;
    });
    add('findRandomPointAroundCircle 3 m', BATCH, () => {
        const random = createRandom(1);
        let total = 0;
        for (let i = 0; i < near.length; i++) {
            const { a } = near[i];
            findRandomPointAroundCircle(nearest, world, a.ref, a.position, 3, filter, random);
            total += nearest.position[0];
        }
        return total;
    });
};

const CROWD_UPDATES = 100;

/** Simulates a crowd from the start. Every agent gets a new target every 200 updates. */
const benchCrowd = (name: string, getWorld: () => World, count: number, avoidsObstacles = true) => {
    if (!`crowd/${name}`.includes(only)) return;
    const world = getWorld();
    const rand = createRandom(99);
    const random = () => {
        const point = createNearestPoly();
        findRandomPoint(point, world, DEFAULT_FILTER, rand);
        return point;
    };
    const starts = Array.from({ length: count }, random);
    const targets = Array.from({ length: count * 2 }, random);
    const actions = crowdActions(world);
    bench(`crowd/${name}`, CROWD_UPDATES, () => {
        const agents = starts.map((start) => {
            const agent = actions.addAgent(start.position);
            agent.add(Separation);
            if (avoidsObstacles) agent.add(ObstacleAvoidance);
            return agent;
        });
        const setTarget = (i: number) => {
            const target = targets[i % targets.length];
            actions.requestMoveTarget(agents[i % count], target.ref, target.position);
        };
        for (let i = 0; i < count; i++) setTarget(i);
        let next = count;
        for (let update = 0; update < CROWD_UPDATES; update++) {
            for (; next < count + (count * (update + 1)) / 200; next++) setTarget(next);
            updateCrowd(world, 1 / 60);
        }
        let total = 0;
        for (const agent of agents) {
            const { position } = agent.get(Motion)!;
            total += position[0] + position[2];
        }
        for (const agent of agents) agent.destroy();
        return total;
    });
};

function cached<T>(create: () => T) {
    let value: T | undefined;
    return () => {
        value ??= create();
        return value;
    };
}
const navTestScene = loadNavTest();
const worldScene = createBoxes(42, 300, 50);
const navTest = cached(() => {
    const world = createWorld();
    generateActions(world).generateSoloNavMesh(navTestScene.positions, navTestScene.indices, options);
    return world;
});
const boxes = cached(() => {
    const world = createWorld();
    generateActions(world).generateTiledNavMesh(worldScene.positions, worldScene.indices, tiledOptions);
    return world;
});
benchGenerate('nav-test', navTestScene);
benchGenerate('world', worldScene);

// Both edits use one world. Charge for one direction and check both, just as in Rust.
for (const name of ['edit/world/full', 'edit/world/incremental']) {
    if (!name.includes(only)) continue;
    const world = createWorld();
    const { raised, changed } = raiseBox(worldScene);
    const bounds = name === 'edit/world/incremental' ? changed : undefined;
    generateActions(world).generateTiledNavMesh(worldScene.positions, worldScene.indices, tiledOptions);
    const build = (scene: Scene) => {
        generateActions(world).generateTiledNavMesh(scene.positions, scene.indices, tiledOptions, bounds);
        return countLinks(world);
    };
    bench(name, 2, () => build(raised) * 1e6 + build(worldScene));
    world.destroy();
}

benchQueries('nav-test', navTest);
benchQueries('world', boxes);
if (`crowd/`.startsWith(only) || only.startsWith('crowd/')) {
    benchCrowd('world, 100 agents', boxes, 100);
    benchCrowd('world, 1000 agents', boxes, 1000);
    benchCrowd('world, 1000 agents, without obstacle avoidance', boxes, 1000, false);
    benchCrowd('nav-test, 100 agents', navTest, 100);
}
