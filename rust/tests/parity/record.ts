// Records what the TypeScript implementation returns for the scenarios in ../parity.rs, as a digest per section.
// The Rust test runs the same scenarios and has to end up with the same digests, so any difference in any bit of any
// value fails it. Run this from the repository root after changing behaviour:
//
//   TSX_TSCONFIG_PATH=bench/tsconfig.json bench/node_modules/.bin/tsx rust/tests/parity/record.ts
//
// Set PARITY_DUMP to a directory to also write the raw values of every section, here and in the Rust test, to find
// out what differs.

import { mkdirSync, writeFileSync } from 'node:fs';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import {
    crowd,
    floodFillNavMesh,
    generateSoloNavMesh,
    generateTiledNavMesh,
    mergePositionsAndIndices,
    obstacleAvoidance,
} from '../../../blocks';
import * as N from '../../../src';
import { createBoxes, createRandom, loadNavTest, type Scene } from './scenes';

const dumpDir = process.env.PARITY_DUMP;
const only = process.env.PARITY_ONLY;
if (dumpDir) mkdirSync(`${dumpDir}/ts`, { recursive: true });

// --- recording ---

const lines: string[] = [];

const digest = (values: number[]): string => {
    const floats = new Float64Array(values.length);
    // adding zero turns -0 into 0
    for (let i = 0; i < values.length; i++) floats[i] = values[i] + 0;
    if (values.some((v) => typeof v !== 'number')) throw new Error('not a number');
    const words = new Uint32Array(floats.buffer);
    let a = 0x811c9dc5 | 0;
    let b = 0x1b873593 | 0;
    for (let i = 0; i < words.length; i++) {
        a = Math.imul(a ^ words[i], 0x01000193);
        a = (a << 13) | (a >>> 19);
        b = Math.imul((b + words[i]) | 0, 0x5bd1e995);
        b ^= b >>> 15;
    }
    const hex = (v: number) => (v >>> 0).toString(16).padStart(8, '0');
    return hex(a) + hex(b);
};

let scenario = '';
const record = (section: string, values: number[]) => {
    const name = `${scenario}/${section}`;
    lines.push(`${name} ${values.length} ${digest(values)}`);
    if (dumpDir) writeFileSync(`${dumpDir}/ts/${name.replaceAll('/', '.')}`, `${values.join('\n')}\n`);
};

// --- generation ---

type Options = {
    cellSize: number;
    cellHeight: number;
    radius: number;
    climb: number;
    height: number;
    slope: number;
    borderSize: number;
    minRegionArea: number;
    mergeRegionArea: number;
    maxError: number;
    maxEdgeLength: number;
    maxVertices: number;
    sampleDistance: number;
    sampleMaxError: number;
    partition: 'watershed' | 'monotone' | 'layers';
    tessellation: number;
    edit?: (chf: N.CompactHeightfield, hf: Box3) => void;
    editSolid?: (hf: N.Heightfield, ctx: N.BuildContextState) => void;
};

const defaults: Options = {
    cellSize: 0.15,
    cellHeight: 0.15,
    radius: 1,
    climb: 4,
    height: 2,
    slope: 45,
    borderSize: 0,
    minRegionArea: 8,
    mergeRegionArea: 20,
    maxError: 1.3,
    maxEdgeLength: 12,
    maxVertices: 5,
    sampleDistance: 0.9,
    sampleMaxError: 0.15,
    partition: 'watershed',
    tessellation: N.ContourBuildFlags.CONTOUR_TESS_WALL_EDGES,
};

const buildTile = (scene: Scene, o: Options, bounds: Box3, w: number, h: number, sink: Map<string, number[]>) => {
    const out = (section: string): number[] => {
        let values = sink.get(section);
        if (!values) {
            values = [];
            sink.set(section, values);
        }
        return values;
    };
    const append = (section: string, values: ArrayLike<number>) => {
        const target = out(section);
        for (let i = 0; i < values.length; i++) target.push(values[i]);
    };

    const ctx = N.BuildContext.create();
    const triAreas = new Uint8Array(scene.indices.length / 3);
    N.markWalkableTriangles(scene.positions, scene.indices, triAreas, o.slope);
    append('triangle-areas', triAreas);

    const hf = N.createHeightfield(w, h, bounds, o.cellSize, o.cellHeight);
    N.rasterizeTriangles(ctx, hf, scene.positions, scene.indices, triAreas, o.climb);
    o.editSolid?.(hf, ctx);
    const recordSolid = (section: string) => {
        const target = out(section);
        for (const head of hf.spans) {
            for (let span = head; span; span = span.next) target.push(span.min, span.max, span.area);
            target.push(-1);
        }
    };
    recordSolid('heightfield');
    N.filterLowHangingWalkableObstacles(hf, o.climb);
    recordSolid('filter-low-hanging');
    N.filterLedgeSpans(hf, o.height, o.climb);
    recordSolid('filter-ledges');
    N.filterWalkableLowHeightSpans(hf, o.height);
    recordSolid('filter-low-height');

    const chf = N.buildCompactHeightfield(ctx, o.height, o.climb, hf);
    {
        const target = out('compact');
        for (let z = 0; z < h; z++) {
            for (let x = 0; x < w; x++) {
                const cell = chf.cells[x + z * w];
                target.push(cell.count);
                for (let i = cell.index; i < cell.index + cell.count; i++) {
                    const span = chf.spans[i];
                    target.push(span.y, span.h, chf.areas[i]);
                    for (let dir = 0; dir < 4; dir++) {
                        const con = N.getCon(span, dir);
                        const [dx, dz] = N.DIR_OFFSETS[dir];
                        target.push(con === N.NOT_CONNECTED ? -1 : chf.cells[x + dx + (z + dz) * w].index + con);
                    }
                }
            }
        }
    }
    N.erodeWalkableArea(o.radius, chf);
    append('erode', chf.areas);
    o.edit?.(chf, bounds);
    append('areas', chf.areas);
    if (o.partition === 'watershed') {
        N.buildDistanceField(chf);
        out('distances').push(chf.maxDistance);
        append('distances', chf.distances);
        N.buildRegions(ctx, chf, o.borderSize, o.minRegionArea, o.mergeRegionArea);
    } else if (o.partition === 'monotone') {
        N.buildRegionsMonotone(ctx, chf, o.borderSize, o.minRegionArea, o.mergeRegionArea);
    } else {
        N.buildLayerRegions(ctx, chf, o.borderSize, o.minRegionArea);
    }
    out('regions').push(chf.maxRegions);
    append(
        'regions',
        chf.spans.map((s) => s.region),
    );

    const contours = N.buildContours(ctx, chf, o.maxError, o.maxEdgeLength, o.tessellation);
    out('contours').push(contours.contours.length, contours.width, contours.height, ...contours.bounds);
    for (const c of contours.contours) {
        out('contours').push(c.reg, c.area, c.nVertices, c.nRawVertices);
        append('contours', c.vertices);
        append('contours', c.rawVertices);
    }

    const mesh = N.buildPolyMesh(ctx, contours, o.maxVertices);
    for (let i = 0; i < mesh.nPolys; i++) {
        if (mesh.areas[i] === N.WALKABLE_AREA) mesh.areas[i] = 0;
        // some polys can be excluded by the query filter
        mesh.flags[i] = i % 11 === 10 ? 2 : 1;
    }
    out('poly-mesh').push(mesh.nVertices, mesh.nPolys, ...mesh.bounds);
    append('poly-mesh', mesh.vertices.slice(0, mesh.nVertices * 3));
    append('poly-mesh', mesh.polys.slice(0, mesh.nPolys * o.maxVertices));
    append('poly-mesh', mesh.regions.slice(0, mesh.nPolys));
    append('poly-mesh', mesh.areas.slice(0, mesh.nPolys));

    const detail = N.buildPolyMeshDetail(ctx, mesh, chf, o.sampleDistance, o.sampleMaxError);
    append('detail', detail.meshes);
    append('detail', detail.vertices);
    append('detail', detail.triangles);

    const tilePolys = N.polyMeshToTilePolys(mesh);
    append('tile', tilePolys.vertices);
    for (const poly of tilePolys.polys) out('tile').push(poly.vertices.length, ...poly.vertices, ...poly.neis);
    const tileDetail = N.polyMeshDetailToTileDetailMesh(tilePolys.polys, detail);
    for (const m of tileDetail.detailMeshes) out('tile').push(m.verticesBase, m.verticesCount, m.trianglesBase, m.trianglesCount);
    append('tile', tileDetail.detailVertices);

    out('log-count').push(ctx.logs.length);

    return { mesh, tilePolys, tileDetail };
};

const tileParams = (o: Options, { mesh, tilePolys, tileDetail }: ReturnType<typeof buildTile>, tileX: number, tileY: number) =>
    N.buildTile({
        bounds: mesh.bounds,
        ...tilePolys,
        ...tileDetail,
        tileX,
        tileY,
        tileLayer: 0,
        cellSize: o.cellSize,
        cellHeight: o.cellHeight,
        walkableHeight: o.height * o.cellHeight,
        walkableRadius: o.radius * o.cellSize,
        walkableClimb: o.climb * o.cellHeight,
    });

const recordNavMesh = (section: string, navMesh: N.NavMesh) => {
    const out: number[] = [];
    for (const node of navMesh.nodes) {
        if (!node.allocated) {
            out.push(-1);
            continue;
        }
        out.push(node.ref, node.area, node.flags, node.links.length);
        for (const l of node.links) {
            const link = navMesh.links[l];
            out.push(link.toNodeRef, link.edge, link.side, link.bmin, link.bmax);
        }
    }
    record(section, out);
};

const generate = (scene: Scene, o: Options, tileSize: number): N.NavMesh => {
    const sink = new Map<string, number[]>();
    const bounds: Box3 = [0, 0, 0, 0, 0, 0];
    N.calculateMeshBounds(bounds, scene.positions, scene.indices);
    const [w, h] = N.calculateGridSize([0, 0], bounds, o.cellSize);
    sink.set('bounds', [...bounds, w, h]);
    const navMesh = N.createNavMesh();
    if (tileSize === 0) {
        const built = buildTile(scene, o, [...bounds], w, h, sink);
        navMesh.tileWidth = built.mesh.bounds[3] - built.mesh.bounds[0];
        navMesh.tileHeight = built.mesh.bounds[5] - built.mesh.bounds[2];
        navMesh.origin = [built.mesh.bounds[0], built.mesh.bounds[1], built.mesh.bounds[2]];
        N.addTile(navMesh, tileParams(o, built, 0, 0));
    } else {
        const size = tileSize * o.cellSize;
        navMesh.tileWidth = navMesh.tileHeight = size;
        navMesh.origin = [bounds[0], bounds[1], bounds[2]];
        const border = o.borderSize * o.cellSize;
        for (let x = 0; x < Math.ceil(w / tileSize); x++) {
            for (let y = 0; y < Math.ceil(h / tileSize); y++) {
                const tileBounds: Box3 = [
                    bounds[0] + x * size - border,
                    bounds[1],
                    bounds[2] + y * size - border,
                    bounds[0] + (x + 1) * size + border,
                    bounds[4],
                    bounds[2] + (y + 1) * size + border,
                ];
                const cells = tileSize + o.borderSize * 2;
                const built = buildTile(scene, o, tileBounds, cells, cells, sink);
                if (built.mesh.nPolys > 0) N.addTile(navMesh, tileParams(o, built, x, y));
            }
        }
    }
    for (const [section, values] of sink) record(section, values);
    recordNavMesh('nav-mesh', navMesh);
    return navMesh;
};

// --- queries ---

const ref = (r: number | null | undefined) => r ?? -1;
const bool = (v: unknown) => (v ? 1 : 0);

const runQueries = (navMesh: N.NavMesh, seed: number, count: number) => {
    const rand = createRandom(seed);
    const outputs = new Map<string, number[]>();
    const add = (section: string, ...values: number[]) => {
        let target = outputs.get(section);
        if (!target) {
            target = [];
            outputs.set(section, target);
        }
        for (const v of values) target.push(v);
    };
    /** failures don't have other values in Rust */
    const addResult = (section: string, success: boolean, ...values: number[]) =>
        success ? add(section, 1, ...values) : add(section, 0);
    const he: Vec3 = [1, 1, 1];
    const all = N.ANY_QUERY_FILTER;
    const some = N.createDefaultQueryFilter();
    some.excludeFlags = 2;
    /** a filter whose cost depends on every argument */
    const costly: N.QueryFilter = {
        passFilter: (r, nav) => (N.getNodeByRef(nav, r).flags & 1) !== 0,
        getCost(a, b, nav, prev, cur, next) {
            const d = Math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2);
            const scale = 1 + (N.getNodeRefIndex(cur) % 3) + (prev === undefined ? 0.25 : 0) + (next === undefined ? 0.5 : 0);
            return d * scale;
        },
    };

    const addStraight = (section: string, r: N.FindStraightPathResult) => {
        const F = N.FindStraightPathResultFlags;
        addResult(section, r.success, bool(r.flags & F.PARTIAL_PATH), bool(r.flags & F.MAX_POINTS_REACHED), r.path.length);
        if (r.success) for (const p of r.path) add(section, ...p.position, p.type, p.flags, ref(p.nodeRef));
    };
    const addNodePath = (section: string, r: N.FindNodePathResult) =>
        addResult(section, r.success, bool(r.flags & N.FindNodePathResultFlags.COMPLETE_PATH), r.path.length, ...r.path);

    for (let i = 0; i < count; i++) {
        const filter = [all, some, costly][i % 3];
        const a = N.findRandomPoint(navMesh, filter, rand);
        const b = N.findRandomPoint(navMesh, filter, rand);
        for (const p of [a, b]) addResult('random-point', p.success, ref(p.nodeRef), ...p.position);
        if (!a.success || !b.success) continue;
        const near: Vec3 = [
            a.position[0] + (rand() - 0.5) * 4,
            a.position[1] + (rand() - 0.5),
            a.position[2] + (rand() - 0.5) * 4,
        ];
        const around = N.findRandomPointAroundCircle(navMesh, a.nodeRef, a.position, 0.2 + rand() * 3, filter, rand);
        addResult('random-point-around', around.success, ref(around.nodeRef), ...around.position);

        for (const extent of [he, [3, 2, 3] as Vec3]) {
            const r = N.findNearestPoly(N.createFindNearestPolyResult(), navMesh, near, extent, filter);
            addResult('nearest-poly', r.success, ref(r.nodeRef), ...r.position);
        }
        const box: Box3 = [near[0] - 2, near[1] - 1, near[2] - 2, near[0] + 2, near[1] + 1, near[2] + 2];
        const polys = N.queryPolygons(navMesh, box, filter);
        add('query-polygons', polys.length, ...polys);

        const cp = N.getClosestPointOnPoly(N.createGetClosestPointOnPolyResult(), navMesh, b.nodeRef, near);
        addResult('closest-point', cp.success, bool(cp.isOverPoly), ...cp.position);
        const boundary: Vec3 = [0, 0, 0];
        const isPoly = N.getClosestPointOnPolyBoundary(boundary, navMesh, b.nodeRef, near);
        addResult('closest-point-boundary', isPoly, ...boundary);

        for (const target of [near, b.position]) {
            const m = N.moveAlongSurface(navMesh, a.nodeRef, a.position, target, filter);
            addResult('move-along-surface', m.success, ref(m.nodeRef), ...m.position, m.visited.length, ...m.visited);
            const plain = N.raycast(navMesh, a.nodeRef, a.position, target, filter);
            const costs = N.raycastWithCosts(navMesh, a.nodeRef, a.position, target, filter, b.nodeRef);
            for (const r of [plain, costs]) {
                add('raycast', r.t, ...r.hitNormal, r.hitEdgeIndex, r.pathCost, r.path.length, ...r.path);
            }
        }

        const hood = N.findLocalNeighbourhood(navMesh, a.nodeRef, a.position, 0.5 + rand() * 3, filter);
        addResult('local-neighbourhood', hood.success, hood.nodeRefs.length, ...hood.nodeRefs);
        for (const portals of [false, true]) {
            const walls = N.getPolyWallSegments(navMesh, a.nodeRef, filter, portals);
            addResult(
                'wall-segments',
                walls.success,
                walls.segmentRefs.length,
                ...walls.segmentVerts,
                ...walls.segmentRefs.map(ref),
            );
        }

        const nodePath = N.findNodePath(navMesh, a.nodeRef, b.nodeRef, a.position, b.position, filter);
        addNodePath('node-path', nodePath);
        const nodes = Object.values(nodePath.nodes).flat();
        nodes.sort((x, y) => x.nodeRef - y.nodeRef || x.state - y.state);
        for (const n of nodes) {
            const isOpen = bool(n.flags & N.NODE_FLAG_OPEN);
            const isClosed = bool(n.flags & N.NODE_FLAG_CLOSED);
            add('node-path-search', n.nodeRef, n.state, isOpen, isClosed, n.cost, n.total, ref(n.parentNodeRef), ...n.position);
        }
        addNodePath(
            'node-path-any-angle',
            N.findNodePath(navMesh, a.nodeRef, b.nodeRef, a.position, b.position, filter, { raycastDistance: 5 }),
        );

        for (const flags of [0, N.SlicedFindNodePathInitFlags.ANY_ANGLE]) {
            const query = N.createSlicedNodePathQuery();
            const S = N.SlicedFindNodePathStatusFlags;
            let status = N.initSlicedFindNodePath(navMesh, query, a.nodeRef, b.nodeRef, a.position, b.position, filter, flags);
            // every other search is cut short, and finalized against another path
            const partial = i % 2 === 1;
            let budget = partial ? 12 : Number.POSITIVE_INFINITY;
            while (query.status & S.IN_PROGRESS && budget > 0) {
                add('sliced', N.updateSlicedFindNodePath(navMesh, query, 5));
                budget -= 5;
            }
            status = query.status;
            add('sliced', bool(status & S.SUCCESS), bool(status & S.PARTIAL_RESULT), bool(status & S.IN_PROGRESS));
            const r = partial
                ? N.finalizeSlicedFindNodePathPartial(navMesh, query, nodePath.path)
                : N.finalizeSlicedFindNodePath(navMesh, query);
            addResult('sliced', (r.status & S.SUCCESS) !== 0, r.path.length, ...r.path);
        }

        const broken = nodePath.path.filter((_, k) => k !== nodePath.path.length - 3);
        for (const path of [nodePath.path, broken]) {
            for (const options of [0, N.FindStraightPathOptions.ALL_CROSSINGS, N.FindStraightPathOptions.AREA_CROSSINGS]) {
                for (const max of [null, 1, 4]) {
                    addStraight('straight-path', N.findStraightPath(navMesh, a.position, b.position, path, max, options));
                }
            }
        }

        for (const raycastDistance of [0, 3]) {
            const p = N.findPath(navMesh, near, b.position, he, filter, { raycastDistance });
            const F = N.FindPathResultFlags;
            addResult(
                'path',
                p.success,
                bool(p.flags & F.COMPLETE_PATH),
                ref(p.startNodeRef),
                ref(p.endNodeRef),
                ...p.startPosition,
                ...p.endPosition,
                p.path.length,
            );
            if (p.success) for (const q of p.path) add('path', ...q.position, q.type, q.flags, ref(q.nodeRef));
        }
        if (i % 4 === 0) {
            const p = N.findSmoothPath(navMesh, a.position, b.position, he, filter, {
                stepSize: 0.5,
                slop: 0.01,
                maxPoints: 128,
            });
            const F = N.FindSmoothPathResultFlags;
            addResult('smooth-path', p.success, bool(p.flags & F.COMPLETE_PATH), p.path.length);
            for (const q of p.path) add('smooth-path', ...q.position, q.type, q.flags, ref(q.nodeRef));
        }
        if (i % 16 === 0) {
            const flood = floodFillNavMesh(navMesh, [a.nodeRef]);
            add('flood-fill', flood.reachable.length, ...flood.reachable, ...flood.unreachable);
        }
    }
    for (const [section, values] of outputs) record(section, values);
};

/** adds off-mesh connections, then removes and re-adds tiles and connections */
const churn = (navMesh: N.NavMesh, seed: number) => {
    const rand = createRandom(seed);
    const ids: number[] = [];
    for (let i = 0; i < 12; i++) {
        const start = N.findRandomPoint(navMesh, N.ANY_QUERY_FILTER, rand).position;
        const end = N.findRandomPoint(navMesh, N.ANY_QUERY_FILTER, rand).position;
        // some start in the air, or connect to nothing
        if (i % 4 === 3) start[1] += 0.3;
        if (i === 7) end[1] += 100;
        ids.push(N.addOffMeshConnection(navMesh, { start, end, radius: 0.5, direction: i % 3 === 0 ? 0 : 1, flags: 1, area: 5 }));
    }
    N.removeOffMeshConnection(navMesh, ids[4]);
    record(
        'off-mesh/connected',
        ids.map((id) => bool(N.isOffMeshConnectionConnected(navMesh, id))),
    );
    recordNavMesh('off-mesh/nav-mesh', navMesh);

    const tiles = Object.values(navMesh.tiles);
    if (tiles.length > 4) {
        const removed = tiles.filter((_, i) => i % 3 === 1);
        for (const tile of removed) N.removeTile(navMesh, tile.tileX, tile.tileY, tile.tileLayer);
        recordNavMesh('removed-tiles/nav-mesh', navMesh);
        for (const tile of removed.reverse()) N.addTile(navMesh, tile);
        // replaces a tile that is already there
        N.addTile(navMesh, removed[0]);
        recordNavMesh('readded-tiles/nav-mesh', navMesh);
    }
};

// --- crowds ---

const agentParams = (i: number, rand: () => number): crowd.AgentParams => ({
    radius: 0.1 + rand() * 0.3,
    height: 0.5 + rand(),
    maxAcceleration: 4 + rand() * 16,
    maxSpeed: 1 + rand() * 4,
    collisionQueryRange: 1 + rand() * 3,
    pathOptimizationRange: i % 5 === 0 ? 3 : undefined,
    separationWeight: rand() * 3,
    // every combination of flags
    updateFlags: i % 32,
    queryFilter: N.DEFAULT_QUERY_FILTER,
    obstacleAvoidance: {
        ...crowd.DEFAULT_OBSTACLE_AVOIDANCE_PARAMS,
        adaptiveDivs: 5 + (i % 4),
        adaptiveRings: 1 + (i % 3),
    },
    autoTraverseOffMeshConnections: i % 7 !== 0,
});

/** Agents get random targets, velocities and resets. A third of them starts in a small area. */
const runCrowd = (navMesh: N.NavMesh, seed: number, count: number, updates: number, onUpdate?: (update: number) => void) => {
    const rand = createRandom(seed);
    const filter = N.DEFAULT_QUERY_FILTER;
    const c = crowd.create(0.6);
    // little enough that some agents have to wait
    c.maxIterationsPerUpdate = 100;
    c.maxIterationsPerAgent = 40;
    c.quickSearchIterations = 8;
    const ids: string[] = [];
    const center = N.findRandomPoint(navMesh, filter, rand);
    for (let i = 0; i < count; i++) {
        let position: Vec3 = [...N.findRandomPoint(navMesh, filter, rand).position];
        if (i % 3 === 0)
            position = N.findRandomPointAroundCircle(navMesh, center.nodeRef, center.position, 1.5, filter, rand).position;
        if (i % 30 === 3) position = c.agents[ids[i - 3]].position;
        if (i % 20 === 5) position[1] += 50;
        ids.push(crowd.addAgent(c, navMesh, position, agentParams(i, rand)));
    }
    const motion: number[] = [];
    const states: number[] = [];
    const paths: number[] = [];
    const surroundings: number[] = [];
    for (let update = 0; update < updates; update++) {
        for (let i = 0; i < (update === 0 ? count : 2); i++) {
            const agent = update === 0 ? i : Math.floor(rand() * ids.length);
            const action = rand();
            const target = N.findRandomPoint(navMesh, filter, rand);
            if (action < 0.8) crowd.requestMoveTarget(c, ids[agent], target.nodeRef, target.position);
            else if (action < 0.9) crowd.requestMoveVelocity(c, ids[agent], [rand() * 4 - 2, 0, rand() * 4 - 2]);
            else if (action < 0.95) crowd.resetMoveTarget(c, ids[agent]);
            else if (action < 0.98) crowd.completeOffMeshConnection(c, ids[agent]);
            else {
                crowd.removeAgent(c, ids[agent]);
                ids.splice(agent, 1);
                ids.push(crowd.addAgent(c, navMesh, [...target.position], agentParams(update, rand)));
            }
        }
        onUpdate?.(update);
        crowd.update(c, navMesh, update % 10 === 0 ? 0.1 : 1 / 30);
        for (const id of ids) {
            const agent = c.agents[id];
            motion.push(...agent.position, ...agent.velocity, ...agent.desiredVelocity);
            const at = bool(crowd.isAgentAtTarget(c, id, 0.5));
            states.push(agent.state, agent.targetState, bool(agent.targetPathIsPartial), at, agent.offMeshAnimation?.t ?? -1);
            if (update % 5 > 0) continue;
            paths.push(...agent.corridor.position, ...agent.corridor.target, agent.corridor.path.length, ...agent.corridor.path);
            for (const corner of agent.corners) paths.push(...corner.position, corner.nodeRef ?? -1, corner.type);
            surroundings.push(agent.neis.length, ...agent.neis.map((nei) => ids.indexOf(nei.agentId)));
            for (const segment of agent.boundary.segments) surroundings.push(...segment.s);
        }
    }
    record('motion', motion);
    record('states', states);
    record('paths', paths);
    record('surroundings', surroundings);
};

const runObstacleAvoidance = (seed: number, count: number) => {
    const rand = createRandom(seed);
    const point = (size: number): Vec3 => [(rand() - 0.5) * size, (rand() - 0.5) * 0.2, (rand() - 0.5) * size];
    const adaptive: number[] = [];
    const grid: number[] = [];
    for (let i = 0; i < count; i++) {
        const query = obstacleAvoidance.createObstacleAvoidanceQuery(32, 32);
        const position = point(1);
        for (let j = 0; j < i % 12; j++)
            obstacleAvoidance.addCircleObstacle(query, point(6), 0.1 + rand() * 0.4, point(4), point(4));
        for (let j = 0; j < i % 5; j++) {
            const start = point(5);
            const end = point(5);
            // some touch the agent
            obstacleAvoidance.addSegmentObstacle(query, j === 3 ? position : start, end);
        }
        const params = {
            velBias: rand() * 0.8,
            weightDesVel: rand() * 3,
            weightCurVel: rand() * 2,
            weightSide: rand() * 2,
            weightToi: rand() * 4,
            horizTime: 0.5 + rand() * 3,
            gridSize: 5 + (i % 20),
            adaptiveDivs: 1 + (i % 33),
            adaptiveRings: 1 + (i % 4),
            adaptiveDepth: 1 + (i % 6),
        };
        const radius = 0.1 + rand() * 0.4;
        const maxSpeed = i % 50 === 7 ? 0 : 1 + rand() * 4;
        const velocity = point(4);
        const desired: Vec3 = i % 25 === 3 ? [0, 0, 0] : point(4);
        const out: Vec3 = [0, 0, 0];
        obstacleAvoidance.sampleVelocityAdaptive(query, position, radius, maxSpeed, velocity, desired, params, out);
        adaptive.push(...out);
        grid.push(...obstacleAvoidance.sampleVelocityGrid(query, position, radius, maxSpeed, velocity, desired, params).nvel);
    }
    record('adaptive', adaptive);
    record('grid', grid);
};

// --- scenarios ---

const run = (name: string, f: () => void) => {
    if (only && !name.includes(only)) return;
    scenario = name;
    f();
};

const navTest = loadNavTest();

run('nav-test', () => {
    const navMesh = generate(navTest, defaults, 0);
    runQueries(navMesh, 1, 150);
    churn(navMesh, 2);
    scenario = 'nav-test-off-mesh';
    runQueries(navMesh, 3, 150);
});
run('nav-test-tiled', () => {
    const navMesh = generate(navTest, { ...defaults, borderSize: 4 }, 32);
    runQueries(navMesh, 4, 150);
    churn(navMesh, 5);
    scenario = 'nav-test-tiled-off-mesh';
    runQueries(navMesh, 6, 150);
});
run('nav-test-monotone', () => {
    generate(navTest, { ...defaults, partition: 'monotone', maxVertices: 6, maxEdgeLength: 0, sampleDistance: 0 }, 0);
});
run('nav-test-layers', () => {
    generate(
        navTest,
        { ...defaults, partition: 'layers', borderSize: 3, radius: 0, maxVertices: 3, maxError: 0.5, tessellation: 3 },
        48,
    );
});
run('nav-test-fine', () => {
    generate(
        navTest,
        {
            ...defaults,
            cellSize: 0.05,
            cellHeight: 0.05,
            radius: 3,
            climb: 8,
            height: 12,
            sampleDistance: 0.3,
            sampleMaxError: 0.05,
        },
        0,
    );
});
run('nav-test-areas', () => {
    const edit = (chf: N.CompactHeightfield, b: Box3) => {
        const x = (b[0] + b[3]) / 2;
        const y = b[1];
        const z = (b[2] + b[5]) / 2;
        N.markBoxArea([x - 3, y, z - 4, x + 1, y + 2, z - 2], 2, chf);
        N.markCylinderArea([x + 3, y, z + 2], 1.7, 3, 3, chf);
        N.markConvexPolyArea([x - 2, 0, z + 1, x, 0, z + 4, x + 2, 0, z + 1.5, x + 0.5, 0, z - 0.5], y, y + 4, 4, chf);
        N.markRotatedBoxArea([x - 3, y + 1, z + 3], [1.5, 1, 0.5], 0, 5, chf);
        N.erodeAndMarkWalkableAreas(
            1,
            [
                { areaId: 7, walkableRadiusVoxels: 5 },
                { areaId: 6, walkableRadiusVoxels: 3 },
            ],
            chf,
        );
        N.medianFilterWalkableArea(chf);
    };
    const navMesh = generate(navTest, { ...defaults, edit, tessellation: 3 }, 0);
    runQueries(navMesh, 7, 60);
});
for (let seed = 1; seed <= 6; seed++) {
    run(`boxes-${seed}`, () => {
        const partition = (['watershed', 'monotone', 'layers'] as const)[seed % 3];
        const scene = createBoxes(seed, 15 * seed);
        const rand = createRandom(seed + 100);
        // shapes on top of the triangles
        const editSolid = (hf: N.Heightfield, ctx: N.BuildContextState) => {
            const p = (): Vec3 => [rand() * 20 - 10, rand() * 3 - 1.2, rand() * 20 - 10];
            const d = (s: number): Vec3 => [(rand() - 0.5) * s, (rand() - 0.5) * s, (rand() - 0.5) * s];
            const plus = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
            for (let i = 0; i < 6; i++) {
                N.rasterizeSphere(hf, p(), 0.2 + rand(), 1, 4, ctx);
                let a = p();
                N.rasterizeCapsule(hf, a, plus(a, d(5)), 0.2 + rand() * 0.6, 0, 4, ctx);
                a = p();
                N.rasterizeCylinder(hf, a, plus(a, i % 2 ? [0, 1.5, 0] : d(5)), 0.2 + rand() * 0.6, 1, 4, ctx);
                const [x, y, z] = d(1);
                const s = 0.3 + rand();
                N.rasterizeBox(
                    hf,
                    p(),
                    [
                        [s, y, 0],
                        [-y * 0.5, s * 0.5, 0],
                        [0, 0, 0.4 + x * 0.3 + z * 0.1],
                    ],
                    1,
                    4,
                    ctx,
                );
                const v = [p(), d(4), d(4), d(4)];
                const verts = [...v[0], ...plus(v[0], v[1]), ...plus(v[0], v[2]), ...plus(v[0], v[3])];
                N.rasterizeConvex(hf, verts, [0, 1, 2, 0, 2, 3, 0, 3, 1, 1, 3, 2], 1, 4, ctx);
            }
        };
        const navMesh = generate(
            scene,
            { ...defaults, partition, borderSize: seed % 2 ? 0 : 3, cellHeight: 0.1, height: 9, climb: 4, editSolid },
            seed % 2 ? 0 : 40,
        );
        runQueries(navMesh, seed + 200, 60);
    });
}

const blockOptions = {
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
const tiledBlockOptions = { ...blockOptions, borderSize: 4, tileSizeVoxels: 32, tileSizeWorld: 32 * 0.15 };

run('blocks', () => {
    const scenes = { 'nav-test': navTest, boxes: createBoxes(9, 80) };
    const merged = mergePositionsAndIndices(Object.values(scenes));
    record('merged-positions', merged[0]);
    record('merged-indices', merged[1]);
    for (const [name, scene] of Object.entries(scenes)) {
        recordNavMesh(`${name}/solo`, generateSoloNavMesh(scene, blockOptions).navMesh);
        recordNavMesh(`${name}/tiled`, generateTiledNavMesh(scene, tiledBlockOptions).navMesh);
    }
});

run('crowd', () => {
    const { navMesh } = generateSoloNavMesh(navTest, blockOptions);
    churn(navMesh, 11);
    runCrowd(navMesh, 12, 120, 600);
});
run('crowd-changing-tiles', () => {
    const { navMesh } = generateTiledNavMesh(createBoxes(9, 80), tiledBlockOptions);
    const removed = Object.values(navMesh.tiles).filter((_, i) => i % 3 === 1);
    runCrowd(navMesh, 13, 80, 400, (update) => {
        if (update === 150) for (const tile of removed) N.removeTile(navMesh, tile.tileX, tile.tileY, tile.tileLayer);
        if (update === 250) for (const tile of removed) N.addTile(navMesh, tile);
    });
});
run('crowd-stacked', () => {
    // identical agents in the same place, with the same target
    const { navMesh } = generateSoloNavMesh(navTest, blockOptions);
    const rand = createRandom(15);
    const c = crowd.create(0.6);
    const start = N.findRandomPoint(navMesh, N.DEFAULT_QUERY_FILTER, rand);
    const end = N.findRandomPoint(navMesh, N.DEFAULT_QUERY_FILTER, rand);
    const params = agentParams(0, rand);
    const motion: number[] = [];
    for (let i = 0; i < 4; i++) {
        crowd.requestMoveTarget(c, crowd.addAgent(c, navMesh, start.position, params), end.nodeRef, end.position);
    }
    for (let update = 0; update < 100; update++) {
        crowd.update(c, navMesh, 1 / 30);
        for (const agent of Object.values(c.agents)) motion.push(...agent.position, ...agent.velocity);
    }
    record('motion', motion);
});
run('obstacle-avoidance', () => runObstacleAvoidance(14, 2000));

if (!only) writeFileSync(new URL('./golden.txt', import.meta.url), `${lines.join('\n')}\n`);
console.log(`${lines.length} sections`);
