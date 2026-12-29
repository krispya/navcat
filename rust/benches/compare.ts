// The TypeScript side of the benchmarks in compare.rs, see run.mjs. Both print a line of JSON per benchmark, with a
// checksum of the results to show that they did the same work.

import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import * as N from 'navcat';
import { crowd, generateSoloNavMesh, generateTiledNavMesh } from 'navcat/blocks';
import { createBoxes, createRandom, loadNavTest, type Scene } from '../tests/parity/scenes';
import { raiseBox } from './edit';
import { bench, MEASURE, median, only, print, quick, WARMUP } from './harness';

const options = {
    cellSize: 0.15,
    cellHeight: 0.15,
    walkableRadiusVoxels: 1,
    walkableRadiusWorld: 0.1,
    walkableClimbVoxels: 4,
    walkableClimbWorld: 0.5,
    walkableHeightVoxels: 2,
    walkableHeightWorld: 0.25,
    walkableSlopeAngleDegrees: 45,
    borderSize: 0,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxSimplificationError: 1.3,
    maxEdgeLength: 12,
    maxVerticesPerPoly: 5,
    detailSampleDistance: 0.9,
    detailSampleMaxError: 0.15,
};
const tiledOptions = { ...options, borderSize: 4, tileSizeVoxels: 64, tileSizeWorld: 64 * 0.15 };

/** Times every step of generating a nav mesh. */
const benchSteps = (scene: string, { positions, indices }: Scene) => {
    const name = `generate/${scene}/step/`;
    if (!name.startsWith(only) && !only.startsWith(name)) return;
    const o = options;
    const steps = new Map<string, number[]>();
    let check = 0;
    let runs = 0;
    const start = performance.now();
    while (runs < (quick ? 4 : 8) || performance.now() - start < (WARMUP + MEASURE) * 3) {
        // the first runs are for warming up
        if (runs === 3 || (runs > 3 && performance.now() - start < WARMUP)) steps.clear();
        runs++;
        const time = <T>(step: string, f: () => T): T => {
            const stepStart = performance.now();
            const result = f();
            const ms = performance.now() - stepStart;
            const times = steps.get(step);
            if (times) times.push(ms);
            else steps.set(step, [ms]);
            return result;
        };
        const ctx = N.BuildContext.create();
        const bounds: Box3 = [0, 0, 0, 0, 0, 0];
        N.calculateMeshBounds(bounds, positions, indices);
        const [w, h] = N.calculateGridSize([0, 0], bounds, o.cellSize);
        const areas = new Uint8Array(indices.length / 3);
        time('mark walkable triangles', () => N.markWalkableTriangles(positions, indices, areas, 45));
        const hf = time('rasterize triangles', () => {
            const hf = N.createHeightfield(w, h, bounds, o.cellSize, o.cellHeight);
            N.rasterizeTriangles(ctx, hf, positions, indices, areas, 4);
            return hf;
        });
        time('filter spans', () => {
            N.filterLowHangingWalkableObstacles(hf, 4);
            N.filterLedgeSpans(hf, 2, 4);
            N.filterWalkableLowHeightSpans(hf, 2);
        });
        const chf = time('build compact heightfield', () => N.buildCompactHeightfield(ctx, 2, 4, hf));
        time('erode walkable area', () => N.erodeWalkableArea(1, chf));
        time('regions: monotone', () => N.buildRegionsMonotone(ctx, chf, 0, o.minRegionArea, o.mergeRegionArea));
        time('regions: layers', () => N.buildLayerRegions(ctx, chf, 0, o.minRegionArea));
        time('build distance field', () => N.buildDistanceField(chf));
        time('regions: watershed', () => N.buildRegions(ctx, chf, 0, o.minRegionArea, o.mergeRegionArea));
        const contours = time('build contours', () =>
            N.buildContours(ctx, chf, o.maxSimplificationError, o.maxEdgeLength, N.ContourBuildFlags.CONTOUR_TESS_WALL_EDGES),
        );
        const mesh = time('build poly mesh', () => N.buildPolyMesh(ctx, contours, o.maxVerticesPerPoly));
        const detail = time('build detail mesh', () =>
            N.buildPolyMeshDetail(ctx, mesh, chf, o.detailSampleDistance, o.detailSampleMaxError),
        );
        time('build and add tile', () => {
            const polys = N.polyMeshToTilePolys(mesh);
            const tileDetail = N.polyMeshDetailToTileDetailMesh(polys.polys, detail);
            const navMesh = N.createNavMesh();
            navMesh.tileWidth = bounds[3] - bounds[0];
            navMesh.tileHeight = bounds[5] - bounds[2];
            navMesh.origin = [bounds[0], bounds[1], bounds[2]];
            const tile = N.buildTile({
                bounds: mesh.bounds,
                ...polys,
                ...tileDetail,
                tileX: 0,
                tileY: 0,
                tileLayer: 0,
                cellSize: o.cellSize,
                cellHeight: o.cellHeight,
                walkableHeight: o.walkableHeightWorld,
                walkableRadius: o.walkableRadiusWorld,
                walkableClimb: o.walkableClimbWorld,
            });
            N.addTile(navMesh, tile);
            check = navMesh.nodes.length * 1e6 + detail.nVertices;
        });
    }
    for (const [step, times] of steps) print(name + step, median(times), check);
};

const linkCount = (navMesh: N.NavMesh) => navMesh.nodes.reduce((n, node) => n + node.links.length, 0);

const benchGenerate = (name: string, scene: Scene) => {
    benchSteps(name, scene);
    bench(`generate/${name}/solo`, 1, () => linkCount(generateSoloNavMesh(scene, options).navMesh));
    bench(`generate/${name}/tiled`, 1, () => linkCount(generateTiledNavMesh(scene, tiledOptions).navMesh));
};

const BATCH = 128;

const benchQueries = (scene: string, navMesh: N.NavMesh) => {
    if (!`query/${scene}/`.startsWith(only) && !only.startsWith(`query/${scene}/`)) return;
    const add = (name: string, count: number, run: () => number) => bench(`query/${scene}/${name}`, count, run);
    const rand = createRandom(1234);
    const filter = N.DEFAULT_QUERY_FILTER;
    const halfExtents: Vec3 = [1, 1, 1];
    const wide: Vec3 = [5, 5, 5];
    const random = () => {
        const { nodeRef, position } = N.findRandomPoint(navMesh, filter, rand);
        return { ref: nodeRef, position: [position[0], position[1], position[2]] as Vec3 };
    };
    const batch = <T>(f: (i: number) => T): T[] => Array.from({ length: BATCH }, (_, i) => f(i));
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
    const sum =
        <T>(items: T[], f: (item: T) => number) =>
        () => {
            let total = 0;
            for (let i = 0; i < items.length; i++) total += f(items[i]);
            return total;
        };
    const end = (path: { position: Vec3 }[]) => path.length + path[path.length - 1].position[0];

    add(
        'findPath across the mesh',
        BATCH,
        sum(far, ({ a, b }) => end(N.findPath(navMesh, a.position, b.position, halfExtents, filter).path)),
    );
    add(
        'findPath short hops',
        BATCH,
        sum(near, ({ a, b }) => N.findPath(navMesh, a.position, b, halfExtents, filter).path.length),
    );
    const nodePath = (raycastDistance?: number) =>
        sum(
            far,
            ({ a, b }) => N.findNodePath(navMesh, a.ref, b.ref, a.position, b.position, filter, { raycastDistance }).path.length,
        );
    add('findNodePath across the mesh', BATCH, nodePath());
    add('findNodePath with raycast shortcuts', BATCH, nodePath(5));
    add('sliced search across the mesh', BATCH, () => {
        const query = N.createSlicedNodePathQuery();
        let total = 0;
        for (const { a, b } of far) {
            N.initSlicedFindNodePath(navMesh, query, a.ref, b.ref, a.position, b.position, filter);
            while (query.status & N.SlicedFindNodePathStatusFlags.IN_PROGRESS) N.updateSlicedFindNodePath(navMesh, query, 50);
            total += N.finalizeSlicedFindNodePath(navMesh, query).path.length;
        }
        return total;
    });
    const paths = far.map(({ a, b }) => ({
        a,
        b,
        path: N.findNodePath(navMesh, a.ref, b.ref, a.position, b.position, filter).path,
    }));
    add(
        'findStraightPath',
        BATCH,
        sum(paths, ({ a, b, path }) => end(N.findStraightPath(navMesh, a.position, b.position, path).path)),
    );
    const smooth = { stepSize: 0.5, slop: 0.01, maxPoints: 512 };
    add(
        'findSmoothPath',
        BATCH,
        sum(far, ({ a, b }) => end(N.findSmoothPath(navMesh, a.position, b.position, halfExtents, filter, smooth).path)),
    );

    const nearest = N.createFindNearestPolyResult();
    add(
        'findNearestPoly within 1 m',
        BATCH,
        sum(points, (p) => N.findNearestPoly(nearest, navMesh, p, halfExtents, filter).position[0]),
    );
    add(
        'findNearestPoly within 5 m',
        BATCH,
        sum(points, (p) => N.findNearestPoly(nearest, navMesh, p, wide, filter).position[0]),
    );
    const bounds: Box3 = [0, 0, 0, 0, 0, 0];
    const queryPolygons = (p: Vec3) => {
        for (let axis = 0; axis < 3; axis++) {
            bounds[axis] = p[axis] - 2;
            bounds[axis + 3] = p[axis] + 2;
        }
        return N.queryPolygons(navMesh, bounds, filter).length;
    };
    add('queryPolygons in a 4 m box', BATCH, sum(points, queryPolygons));
    const closest = N.createGetClosestPointOnPolyResult();
    add(
        'getClosestPointOnPoly',
        BATCH,
        sum(near, ({ a, b }) => N.getClosestPointOnPoly(closest, navMesh, a.ref, b).position[1]),
    );
    add(
        'raycast',
        BATCH,
        sum(near, ({ a, b }) => {
            const { t, path } = N.raycast(navMesh, a.ref, a.position, b, filter);
            return Math.min(t, 1) + path.length;
        }),
    );
    add(
        'moveAlongSurface',
        BATCH,
        sum(near, ({ a, b }) => N.moveAlongSurface(navMesh, a.ref, a.position, b, filter).position[0]),
    );
    add(
        'findLocalNeighbourhood within 2 m',
        BATCH,
        sum(near, ({ a }) => N.findLocalNeighbourhood(navMesh, a.ref, a.position, 2, filter).nodeRefs.length),
    );
    add(
        'getPolyWallSegments',
        BATCH,
        sum(near, ({ a }) => N.getPolyWallSegments(navMesh, a.ref, filter, false).segmentRefs.length),
    );
    add('findRandomPoint', BATCH, () => {
        const random = createRandom(1);
        let total = 0;
        for (let i = 0; i < BATCH; i++) total += N.findRandomPoint(navMesh, filter, random).position[0];
        return total;
    });
    add('findRandomPointAroundCircle 3 m', BATCH, () => {
        const random = createRandom(1);
        return sum(near, ({ a }) => N.findRandomPointAroundCircle(navMesh, a.ref, a.position, 3, filter, random).position[0])();
    });
};

const CROWD_UPDATES = 100;

/** Simulates a crowd from the start. Every agent gets a new target every 200 updates. */
const benchCrowd = (name: string, navMesh: N.NavMesh, count: number, updateFlags: number) => {
    if (!`crowd/${name}`.includes(only)) return;
    const rand = createRandom(99);
    const filter = N.DEFAULT_QUERY_FILTER;
    const random = () => N.findRandomPoint(navMesh, filter, rand);
    const starts = Array.from({ length: count }, random);
    const targets = Array.from({ length: count * 2 }, random);
    const params: crowd.AgentParams = {
        radius: 0.3,
        height: 1.8,
        maxAcceleration: 8,
        maxSpeed: 3.5,
        collisionQueryRange: 3,
        separationWeight: 2,
        updateFlags,
        queryFilter: filter,
    };
    bench(`crowd/${name}`, CROWD_UPDATES, () => {
        const c = crowd.create(0.6);
        const ids = starts.map((start) => crowd.addAgent(c, navMesh, start.position, params));
        const setTarget = (i: number) => {
            const target = targets[i % targets.length];
            crowd.requestMoveTarget(c, ids[i % count], target.nodeRef, target.position);
        };
        for (let i = 0; i < count; i++) setTarget(i);
        let next = count;
        for (let update = 0; update < CROWD_UPDATES; update++) {
            for (; next < count + (count * (update + 1)) / 200; next++) setTarget(next);
            crowd.update(c, navMesh, 1 / 60);
        }
        let total = 0;
        for (const id of ids) total += c.agents[id].position[0] + c.agents[id].position[2];
        return total;
    });
};

const navTest = loadNavTest();
const world = createBoxes(42, 300, 50);
benchGenerate('nav-test', navTest);
benchGenerate('world', world);
if ('edit/world/full'.includes(only)) {
    const { raised } = raiseBox(world);
    const build = (scene: Scene) => linkCount(generateTiledNavMesh(scene, tiledOptions).navMesh);
    bench('edit/world/full', 2, () => build(raised) * 1e6 + build(world));
}
if (`query/`.startsWith(only) || only.startsWith('query/')) {
    benchQueries('nav-test', generateSoloNavMesh(navTest, options).navMesh);
    benchQueries('world', generateTiledNavMesh(world, tiledOptions).navMesh);
}
if (`crowd/`.startsWith(only) || only.startsWith('crowd/')) {
    const all = 1 | 2 | 4 | 8 | 16;
    const navMesh = generateTiledNavMesh(world, tiledOptions).navMesh;
    benchCrowd('world, 100 agents', navMesh, 100, all);
    benchCrowd('world, 1000 agents', navMesh, 1000, all);
    benchCrowd('world, 1000 agents, without obstacle avoidance', navMesh, 1000, all & ~crowd.CrowdUpdateFlags.OBSTACLE_AVOIDANCE);
    benchCrowd('nav-test, 100 agents', generateSoloNavMesh(navTest, options).navMesh, 100, all);
}
