import type { Vec3 } from 'math';
import { vec3 } from 'math';
import { describe, expect, test } from 'vitest';
import {
    addOffMeshConnection,
    addTile,
    buildTile,
    createNavMesh,
    createSlicedNodePathQuery,
    DEFAULT_QUERY_FILTER,
    type ExternalPolygon,
    FindNodePathResultFlags,
    FindPathResultFlags,
    FindStraightPathOptions,
    FindStraightPathResultFlags,
    finalizeSlicedFindNodePath,
    findNearestPoly,
    createFindNearestPolyResult,
    findNodePath,
    findPath,
    findSmoothPath,
    findStraightPath,
    getNodeByRef,
    initSlicedFindNodePath,
    type NavMesh,
    type NodeRef,
    OffMeshConnectionDirection,
    polygonsToNavMeshTilePolys,
    polysToTileDetailMesh,
    type QueryFilter,
    SlicedFindNodePathInitFlags,
    SlicedFindNodePathStatusFlags,
    updateSlicedFindNodePath,
} from '../src';

const SIZE = 12;
const halfExtents: Vec3 = [0.5, 0.5, 0.5];

/** A flat SIZE x SIZE grid of 1m quads, without the quads `isHole` returns true for. */
const createGridNavMesh = (isHole: (x: number, z: number) => boolean = () => false): NavMesh => {
    const vertices: number[] = [];
    for (let z = 0; z <= SIZE; z++) for (let x = 0; x <= SIZE; x++) vertices.push(x, 0, z);
    const polygons: ExternalPolygon[] = [];
    const row = SIZE + 1;
    for (let z = 0; z < SIZE; z++) {
        for (let x = 0; x < SIZE; x++) {
            if (isHole(x, z)) continue;
            const v = z * row + x;
            polygons.push({ vertices: [v, v + row, v + row + 1, v + 1], area: 0, flags: 1 });
        }
    }
    const tilePolys = polygonsToNavMeshTilePolys(polygons, vertices, 0, [0, 0, 0, SIZE, 1, SIZE]);
    const navMesh = createNavMesh();
    navMesh.tileWidth = SIZE;
    navMesh.tileHeight = SIZE;
    addTile(
        navMesh,
        buildTile({
            bounds: [0, 0, 0, SIZE, 1, SIZE],
            ...tilePolys,
            ...polysToTileDetailMesh(tilePolys.polys),
            tileX: 0,
            tileY: 0,
            tileLayer: 0,
            cellSize: 0.1,
            cellHeight: 0.1,
            walkableHeight: 1,
            walkableRadius: 0.1,
            walkableClimb: 0.5,
        }),
    );
    return navMesh;
};

const nearest = (navMesh: NavMesh, position: Vec3): NodeRef => {
    const result = findNearestPoly(createFindNearestPolyResult(), navMesh, position, halfExtents, DEFAULT_QUERY_FILTER);
    expect(result.success).toBe(true);
    return result.nodeRef;
};

/** The first pair of nodes in the path that are not connected by a link. */
const firstGap = (navMesh: NavMesh, path: NodeRef[]): NodeRef[] | undefined => {
    for (let i = 1; i < path.length; i++) {
        const links = getNodeByRef(navMesh, path[i - 1]).links;
        if (!links.some((link) => navMesh.links[link].toNodeRef === path[i])) return [path[i - 1], path[i]];
    }
    return undefined;
};

// a wall across the middle, with a gap at one end
const isWall = (x: number, z: number) => z === 6 && x < 10;
const start: Vec3 = [1.3, 0, 1.4];
const end: Vec3 = [2.2, 0, 10.6];

describe('any-angle paths', () => {
    test('findPath with raycastDistance returns a complete, connected path', () => {
        const navMesh = createGridNavMesh(isWall);
        const result = findPath(navMesh, start, end, halfExtents, DEFAULT_QUERY_FILTER, { raycastDistance: 5 });

        expect(result.flags & FindPathResultFlags.COMPLETE_PATH).toBeTruthy();
        expect(firstGap(navMesh, result.nodePath!.path)).toBeUndefined();
        expect(vec3.distance(result.path[result.path.length - 1].position, end)).toBeLessThan(1e-6);
    });

    test('a sliced search with ANY_ANGLE returns a complete, connected path', () => {
        const navMesh = createGridNavMesh(isWall);
        const endRef = nearest(navMesh, end);
        const query = createSlicedNodePathQuery();
        initSlicedFindNodePath(
            navMesh,
            query,
            nearest(navMesh, start),
            endRef,
            start,
            end,
            DEFAULT_QUERY_FILTER,
            SlicedFindNodePathInitFlags.ANY_ANGLE,
        );
        while (query.status & SlicedFindNodePathStatusFlags.IN_PROGRESS) updateSlicedFindNodePath(navMesh, query, 10);
        const { path } = finalizeSlicedFindNodePath(navMesh, query);

        expect(path[path.length - 1]).toBe(endRef);
        expect(firstGap(navMesh, path)).toBeUndefined();
        const straightPath = findStraightPath(navMesh, start, end, path);
        expect(straightPath.flags & FindStraightPathResultFlags.PARTIAL_PATH).toBe(0);
    });
});

test.each([0, 5])('getCost gets a valid or undefined previous node, with raycastDistance %d', (raycastDistance) => {
    const navMesh = createGridNavMesh(isWall);
    let calls = 0;
    const filter: QueryFilter = {
        passFilter: () => true,
        getCost(a, b, _navMesh, prevRef) {
            calls++;
            // throws for a node that doesn't exist
            const area = prevRef === undefined ? 0 : getNodeByRef(navMesh, prevRef).area;
            return vec3.distance(a, b) * (1 + area);
        },
    };
    const result = findNodePath(navMesh, nearest(navMesh, start), nearest(navMesh, end), start, end, filter, { raycastDistance });
    expect(result.flags & FindNodePathResultFlags.COMPLETE_PATH).toBeTruthy();
    expect(calls).toBeGreaterThan(0);
});

test('query filters can use `this` in getCost', () => {
    class ScaledCostFilter implements QueryFilter {
        calls = 0;
        passFilter() {
            return true;
        }
        getCost(a: Vec3, b: Vec3) {
            this.calls++;
            return vec3.distance(a, b) * 2;
        }
    }

    const navMesh = createGridNavMesh(isWall);
    const startRef = nearest(navMesh, start);
    const endRef = nearest(navMesh, end);

    const filter = new ScaledCostFilter();
    const result = findNodePath(navMesh, startRef, endRef, start, end, filter);
    expect(result.flags & FindNodePathResultFlags.COMPLETE_PATH).toBeTruthy();
    expect(filter.calls).toBeGreaterThan(0);

    const slicedFilter = new ScaledCostFilter();
    const query = createSlicedNodePathQuery();
    initSlicedFindNodePath(navMesh, query, startRef, endRef, start, end, slicedFilter);
    updateSlicedFindNodePath(navMesh, query, 1000);
    expect(query.status).toBe(SlicedFindNodePathStatusFlags.SUCCESS);
    expect(slicedFilter.calls).toBeGreaterThan(0);
});

test('findSmoothPath starting exactly on an off-mesh connection takes the connection', () => {
    // the wall has no gap: the connection is the only way across
    const navMesh = createGridNavMesh((_x, z) => z === 6);
    addOffMeshConnection(navMesh, {
        start,
        end: [2.5, 0, 8.5],
        radius: 0.5,
        direction: OffMeshConnectionDirection.START_TO_END,
        flags: 1,
        area: 0,
    });
    const { path } = findSmoothPath(navMesh, start, end, halfExtents, DEFAULT_QUERY_FILTER, {
        stepSize: 0.5,
        slop: 0.01,
        maxPoints: 256,
    });
    expect(vec3.distance(path[path.length - 1].position, end)).toBeLessThan(1e-6);
});

test('findStraightPath along a disconnected node path does not exceed maxPoints', () => {
    const navMesh = createGridNavMesh(isWall);
    const { path } = findNodePath(navMesh, nearest(navMesh, start), nearest(navMesh, end), start, end, DEFAULT_QUERY_FILTER);
    // leave out a node near the end
    path.splice(path.length - 3, 1);
    expect(firstGap(navMesh, path)).toBeDefined();

    const all = findStraightPath(navMesh, start, end, path, null, FindStraightPathOptions.ALL_CROSSINGS);
    expect(all.flags).toBe(FindStraightPathResultFlags.SUCCESS | FindStraightPathResultFlags.PARTIAL_PATH);

    for (let maxPoints = 1; maxPoints < all.path.length; maxPoints++) {
        const result = findStraightPath(navMesh, start, end, path, maxPoints, FindStraightPathOptions.ALL_CROSSINGS);
        expect(result.path.length).toBe(maxPoints);
        expect(result.flags & FindStraightPathResultFlags.MAX_POINTS_REACHED).toBeTruthy();
    }
});
