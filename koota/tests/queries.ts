import type { Entity, World } from 'koota';
import type { Vec3 } from 'math';
import type { Box3 } from 'math/shapes';
import { createRandom } from '../../rust/tests/parity/scenes';
import { navMeshActions } from '../src/nav-mesh/actions';
import {
    createClosestPoint,
    createNearestPoly,
    findNearestPoly,
    getClosestPointOnPoly,
    getClosestPointOnPolyBoundary,
    queryPolygons,
} from '../src/nav-mesh/closest';
import { ANY_FILTER, createFilter } from '../src/nav-mesh/filter';
import { getFlags } from '../src/nav-mesh/nodes';
import type { TileData } from '../src/nav-mesh/tile-data';
import { Areas, Attached, Links, NodeLinks, Nodes, NodesInUse, TileSources, TilesInUse } from '../src/nav-mesh/traits';
import { queryActions } from '../src/query/actions';
import { floodFill } from '../src/query/flood-fill';
import { MAIN_SEARCH } from '../src/query/memory';
import { createWallSegments, findLocalNeighbourhood, getWallSegments } from '../src/query/neighbourhood';
import { createNodePath, findNodePath, type NodePath } from '../src/query/node-path';
import { createPath, findPath, findSmoothPath, type Path } from '../src/query/path';
import { findRandomPoint, findRandomPointAroundCircle } from '../src/query/random';
import { createRaycastResult, raycast, raycastWithCosts } from '../src/query/raycast';
import { CLOSED, OPEN } from '../src/query/search';
import {
    createStraightPath,
    findStraightPath,
    type PathPoints,
    POINT_END,
    POINT_OFF_MESH,
    readPoint,
} from '../src/query/straight-path';
import { createSurfaceMove, moveAlongSurface } from '../src/query/surface';
import { Complete, InProgress, Searches, Unreachable, Visits } from '../src/query/traits';
import { createRefList, refsToArray, setRefs } from '../src/shared/lists';
import { nameOf, namesOf } from './names';
import type { Sections } from './parity';

const bool = (v: unknown) => (v ? 1 : 0);

/** What the tiles of a nav mesh were made from. */
export function getTileData(world: World): TileData[] {
    return world
        .get(TileSources)!
        .columns.data.slice(0, world.get(TilesInUse)!.count)
        .filter((data) => data !== null);
}

export function recordNavMesh(out: Sections, section: string, world: World) {
    const nodes = world.get(Nodes)!.columns;
    const areas = world.get(Areas)!.columns;
    const nodeLinks = world.get(NodeLinks)!.columns;
    const links = world.get(Links)!.columns;
    const { entity: refs } = nodes;
    for (let index = 0; index < world.get(NodesInUse)!.count; index++) {
        if (refs[index] === -1) {
            out.add(section, -1);
            continue;
        }
        const first = nodeLinks.range[index * 2];
        const count = nodeLinks.range[index * 2 + 1];
        out.add(section, nameOf(world, refs[index]), areas.area[index], areas.flags[index] >>> 0, count);
        for (let link = first; link < first + count; link++) {
            const packed = links.edge[link];
            const to = nameOf(world, refs[links.to[link]]);
            out.add(section, to, packed & 0xff, (packed >>> 8) & 0xff, (packed >>> 16) & 0xff, packed >>> 24);
        }
    }
}

function addPoints(out: Sections, section: string, world: World, points: PathPoints) {
    for (let i = 0; i < points.length; i++) {
        const isOffMesh = bool(points.flags[i] & POINT_OFF_MESH);
        // The TypeScript implementation has 1 for the end, and 2 for the start of an off-mesh connection.
        const flags = points.flags[i] & POINT_END ? 1 : isOffMesh * 2;
        out.add(section, ...readPoint([0, 0, 0], points, i), isOffMesh, flags, nameOf(world, points.refs[i]));
    }
}

export function runQueries(out: Sections, world: World, seed: number, count: number) {
    const rand = createRandom(seed);
    const halfExtents: Vec3 = [1, 1, 1];
    const some = createFilter({ excludeFlags: 2 });
    /** a filter whose cost depends on every argument */
    const costly = createFilter({
        includeFlags: 0,
        passes: (nav, ref) => (getFlags(nav, ref) & 1) !== 0,
        cost(_, a, b, previous, current, next) {
            const d = Math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2);
            return d * (1 + ((nameOf(world, current) >>> 1) % 3) + (previous === -1 ? 0.25 : 0) + (next === -1 ? 0.5 : 0));
        },
    });
    const addNodePath = (section: string, isFound: boolean, path: NodePath) => {
        out.add(section, bool(isFound));
        if (isFound) out.add(section, bool(path.complete), path.nodes.length, ...namesOf(world, path.nodes));
    };
    const addPath = (section: string, error: string | null, path: Path, withEnds: boolean) => {
        out.add(section, bool(error === null));
        if (error !== null) return;
        out.add(section, bool(path.complete));
        if (withEnds)
            out.add(
                section,
                nameOf(world, path.start.ref),
                nameOf(world, path.end.ref),
                ...path.start.position,
                ...path.end.position,
            );
        out.add(section, path.points.length);
        addPoints(out, section, world, path.points);
    };

    for (let i = 0; i < count; i++) {
        const filter = [ANY_FILTER, some, costly][i % 3];
        const a = createNearestPoly();
        const b = createNearestPoly();
        const hasA = findRandomPoint(a, world, filter, rand);
        const hasB = findRandomPoint(b, world, filter, rand);
        if (hasA) out.add('random-point', 1, nameOf(world, a.ref), ...a.position);
        else out.add('random-point', 0);
        if (hasB) out.add('random-point', 1, nameOf(world, b.ref), ...b.position);
        else out.add('random-point', 0);
        if (!hasA || !hasB) continue;
        const [x, y, z] = a.position;
        const near: Vec3 = [x + (rand() - 0.5) * 4, y + (rand() - 0.5), z + (rand() - 0.5) * 4];
        const found = createNearestPoly();
        const addFound = (section: string, isFound: boolean) =>
            isFound ? out.add(section, 1, nameOf(world, found.ref), ...found.position) : out.add(section, 0);
        const radius = 0.2 + rand() * 3;
        addFound('random-point-around', findRandomPointAroundCircle(found, world, a.ref, a.position, radius, filter, rand));

        for (const extent of [halfExtents, [3, 2, 3] as Vec3]) {
            addFound('nearest-poly', findNearestPoly(found, world, near, extent, filter));
        }
        const box: Box3 = [near[0] - 2, near[1] - 1, near[2] - 2, near[0] + 2, near[1] + 1, near[2] + 2];
        const polys = createRefList();
        queryPolygons(polys, world, box, filter);
        out.add('query-polygons', polys.length, ...namesOf(world, polys));

        const closest = createClosestPoint();
        const isPoly = getClosestPointOnPoly(closest, world, b.ref, near);
        if (isPoly) out.add('closest-point', 1, bool(closest.isOverPoly), ...closest.position);
        else out.add('closest-point', 0);
        const boundary: Vec3 = [0, 0, 0];
        if (getClosestPointOnPolyBoundary(boundary, world, b.ref, near)) out.add('closest-point-boundary', 1, ...boundary);
        else out.add('closest-point-boundary', 0);

        for (const target of [near, b.position]) {
            const move = createSurfaceMove();
            const isMoved = moveAlongSurface(move, world, a.ref, a.position, target, filter);
            out.add('move-along-surface', bool(isMoved));
            if (isMoved) {
                out.add(
                    'move-along-surface',
                    nameOf(world, move.ref),
                    ...move.position,
                    move.visited.length,
                    ...namesOf(world, move.visited),
                );
            }
            const plain = createRaycastResult();
            raycast(plain, world, a.ref, a.position, target, filter);
            const costs = createRaycastResult();
            raycastWithCosts(costs, world, a.ref, a.position, target, filter, b.ref);
            for (const r of [plain, costs]) {
                out.add('raycast', r.t, ...r.hitNormal, r.hitEdge, r.pathCost, r.path.length, ...namesOf(world, r.path));
            }
        }

        const hood = createRefList();
        const isValid = findLocalNeighbourhood(hood, world, a.ref, a.position, 0.5 + rand() * 3, filter);
        out.add('local-neighbourhood', bool(isValid));
        if (isValid) out.add('local-neighbourhood', hood.length, ...namesOf(world, hood));
        for (const withPortals of [false, true]) {
            const walls = createWallSegments();
            const hasWalls = getWallSegments(walls, world, a.ref, filter, withPortals);
            out.add('wall-segments', bool(hasWalls));
            if (!hasWalls) continue;
            out.add('wall-segments', walls.length);
            out.addAll('wall-segments', walls.positions, walls.length * 6);
            out.add('wall-segments', ...namesOf(world, walls));
        }

        const nodePath = createNodePath();
        addNodePath('node-path', findNodePath(nodePath, world, a.ref, b.ref, a.position, b.position, filter), nodePath);
        const { entity: refs } = world.get(Nodes)!.columns;
        const { node, state, flags, cost, total, parent, position } = world.get(Visits)!.columns;
        const visits = Array.from({ length: world.get(Searches)!.columns.count[MAIN_SEARCH] }, (_, visit) => [
            nameOf(world, refs[node[visit]]),
            state[visit],
            bool(flags[visit] & OPEN),
            bool(flags[visit] & CLOSED),
            cost[visit],
            total[visit],
            parent[visit] === -1 ? -1 : nameOf(world, refs[node[parent[visit]]]),
            ...position.subarray(visit * 3, visit * 3 + 3),
        ]);
        visits.sort((p, q) => p[0] - q[0] || p[1] - q[1]);
        out.add('node-path-search', ...visits.flat());
        const anyAngle = createNodePath();
        const isFound = findNodePath(anyAngle, world, a.ref, b.ref, a.position, b.position, filter, 5);
        addNodePath('node-path-any-angle', isFound, anyAngle);

        const actions = queryActions(world);
        for (const isAnyAngle of [false, true]) {
            const search = actions.takeSlicedSearch();
            actions.startSlicedSearch(search, a.ref, b.ref, a.position, b.position, filter, isAnyAngle);
            // Every other search is cut short, and finished against another path.
            const isPartial = i % 2 === 1;
            let budget = isPartial ? 12 : Number.POSITIVE_INFINITY;
            while (search.has(InProgress) && budget > 0) {
                out.add('sliced', actions.updateSlicedSearch(search, 5));
                budget -= 5;
            }
            out.add(
                'sliced',
                bool(search.has(Complete) || search.has(Unreachable)),
                bool(search.has(Unreachable)),
                bool(search.has(InProgress)),
            );
            const path = createNodePath();
            const isFinished = isPartial
                ? actions.finishPartialSearch(path, search, nodePath.nodes)
                : actions.finishSlicedSearch(path, search);
            actions.releaseSlicedSearch(search);
            out.add('sliced', bool(isFinished));
            if (isFinished) out.add('sliced', path.nodes.length, ...namesOf(world, path.nodes));
        }

        const broken = createRefList();
        setRefs(
            broken,
            refsToArray(nodePath.nodes).filter((_, k) => k !== nodePath.nodes.length - 3),
        );
        for (const nodes of [nodePath.nodes, broken]) {
            for (const crossings of ['none', 'all', 'areas'] as const) {
                for (const maxPoints of [0, 1, 4]) {
                    const straight = createStraightPath();
                    const options = { maxPoints, crossings };
                    const isFound = findStraightPath(straight, world, a.position, b.position, nodes, options);
                    out.add('straight-path', bool(isFound));
                    if (!isFound) continue;
                    out.add('straight-path', bool(straight.partial), bool(straight.maxPointsReached), straight.points.length);
                    addPoints(out, 'straight-path', world, straight.points);
                }
            }
        }

        const path = createPath();
        for (const distance of [0, 3]) {
            addPath('path', findPath(path, world, near, b.position, halfExtents, filter, distance), path, true);
        }
        if (i % 4 === 0) {
            const options = { stepSize: 0.5, slop: 0.01, maxPoints: 128 };
            const error = findSmoothPath(path, world, a.position, b.position, halfExtents, filter, options);
            addPath('smooth-path', error, path, false);
        }
        if (i % 16 === 0) {
            const { reachable, unreachable } = floodFill(world, [a.ref]);
            out.add('flood-fill', reachable.length, ...[...reachable, ...unreachable].map((node) => nameOf(world, node)));
        }
    }
}

/** Adds off-mesh connections, then removes and re-adds tiles and connections. */
export function churn(out: Sections, world: World, seed: number) {
    const { addTile, removeTile, addOffMeshConnection, removeOffMeshConnection } = navMeshActions(world);
    const rand = createRandom(seed);
    const connections: Entity[] = [];
    const point = createNearestPoly();
    const randomPosition = (): Vec3 => {
        findRandomPoint(point, world, ANY_FILTER, rand);
        return [...point.position];
    };
    for (let i = 0; i < 12; i++) {
        const start = randomPosition();
        const end = randomPosition();
        // some start in the air, or connect to nothing
        if (i % 4 === 3) start[1] += 0.3;
        if (i === 7) end[1] += 100;
        connections.push(addOffMeshConnection({ start, end, radius: 0.5, bidirectional: i % 3 !== 0, flags: 1, area: 5 }));
    }
    removeOffMeshConnection(connections[4]);
    out.add('off-mesh/connected', ...connections.map((connection) => bool(connection.isAlive() && connection.has(Attached))));
    recordNavMesh(out, 'off-mesh/nav-mesh', world);

    const tiles = getTileData(world);
    if (tiles.length > 4) {
        const removed = tiles.filter((_, i) => i % 3 === 1);
        for (const { x, y, layer } of removed) removeTile(x, y, layer);
        recordNavMesh(out, 'removed-tiles/nav-mesh', world);
        for (const tile of removed.reverse()) addTile(tile);
        // replaces a tile that is already there
        addTile(removed[0]);
        recordNavMesh(out, 'readded-tiles/nav-mesh', world);
    }
}
