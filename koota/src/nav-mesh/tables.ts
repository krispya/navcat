import type { Columns, Entity, Trait, TraitRecord, World } from 'koota';
import type { QueryLoops } from '../query/loops';
import { columnsOf, entitiesOf, type RowsByEntity, reserveRows as reserve, rowsByEntity } from '../shared/tables';
import {
    Area,
    BvNode,
    Detail,
    Face,
    FoundTile,
    Link,
    Links,
    Neighbour,
    NodeRef,
    Opening,
    OpenVisit,
    OutlineEdge,
    PathGoal,
    Point,
    Polygon,
    QueryScratch,
    Search,
    TileBounds,
    TileGrid,
    TilePoly,
    TilePosition,
    TileRows,
    TileSource,
    Visit,
    VisitSlot,
} from './traits';

/**
 * The tables of the nav mesh of a world.
 *
 * This isn't data of its own. Koota keeps the same objects for the columns of a table when it grows, so they only have to be looked
 * up once per world.
 */
export type NavMesh = {
    readonly world: World;

    // the traits of a node
    readonly refs: Columns<typeof NodeRef>;
    readonly areas: Columns<typeof Area>;
    readonly nodeLinks: Columns<typeof Links>;
    readonly polygons: Columns<typeof Polygon>;
    readonly details: Columns<typeof Detail>;
    readonly nodeEntities: readonly Entity[];

    readonly links: Columns<typeof Link>;
    readonly points: Columns<typeof Point>;
    readonly faces: Columns<typeof Face>;
    readonly edges: Columns<typeof OutlineEdge>;
    readonly neighbours: Columns<typeof Neighbour>;
    readonly bvNodes: Columns<typeof BvNode>;

    // the traits of a tile
    readonly tilePositions: Columns<typeof TilePosition>;
    readonly tileBounds: Columns<typeof TileBounds>;
    readonly tileRows: Columns<typeof TileRows>;
    readonly tileSources: Columns<typeof TileSource>;
    readonly tilePolys: Columns<typeof TilePoly>;
    readonly tileEntities: readonly Entity[];
    readonly tileRow: RowsByEntity;
    readonly grid: TraitRecord<typeof TileGrid>;

    // the traits of a search
    readonly searches: Columns<typeof Search>;
    readonly pathGoals: Columns<typeof PathGoal>;
    readonly searchEntities: readonly Entity[];
    readonly searchRow: RowsByEntity;

    readonly visits: Columns<typeof Visit>;
    readonly open: Columns<typeof OpenVisit>;
    readonly slots: Columns<typeof VisitSlot>;
    readonly openings: Columns<typeof Opening>;
    readonly found: Columns<typeof FoundTile>;
    readonly scratch: QueryScratch;

    /**
     * The loops of the queries, which are made for the arrays in the columns. `null` until a query asks for them, and again after
     * a table got more rows, which replaces its arrays. See `loopsOf`.
     */
    loops: QueryLoops | null;
    /** `makeLoops` of the queries. It is passed in, because the queries import this module. */
    readonly makeLoops: (world: World) => QueryLoops;
};

const navMeshes = new WeakMap<World, NavMesh>();
/** The world that was asked for last, which usually is the next one too. Looking it up takes longer than a short query. */
let lastNavMesh: NavMesh | null = null;
let lastKey: World | null = null;

/** The tables of the nav mesh that `createNavMesh` added to a world. */
export function navMeshOf(world: World): NavMesh {
    if (world === lastKey) return lastNavMesh!;
    const navMesh = navMeshes.get(world);
    if (navMesh === undefined) throw new Error('add a nav mesh with createNavMesh');
    lastKey = world;
    lastNavMesh = navMesh;
    return navMesh;
}

/**
 * The loops of the queries of a nav mesh, for its columns as they are now. Ask for them in every query, and again after
 * anything that can add rows.
 */
export function loopsOf(navMesh: NavMesh): QueryLoops {
    return navMesh.loops ?? makeLoops(navMesh);
}

function makeLoops(navMesh: NavMesh): QueryLoops {
    const loops = navMesh.makeLoops(navMesh.world);
    navMesh.loops = loops;
    return loops;
}

/**
 * `reserveRows` for the tables of a nav mesh. More rows replace the arrays in the columns, so this forgets the loops that the
 * queries made for them. Everything that adds rows to a table of the nav mesh has to go through this.
 */
export function reserveRows(world: World, count: number, ...traits: Trait[]): boolean {
    if (!reserve(world, count, ...traits)) return false;
    const navMesh = navMeshes.get(world);
    if (navMesh !== undefined) navMesh.loops = null;
    return true;
}

/** Looks up the tables, which all need at least one row. `makeLoops` is the one of the queries. */
export function openTables(world: World, makeLoops: (world: World) => QueryLoops): NavMesh {
    const navMesh: NavMesh = {
        world,
        refs: columnsOf(world, NodeRef),
        areas: columnsOf(world, Area),
        nodeLinks: columnsOf(world, Links),
        polygons: columnsOf(world, Polygon),
        details: columnsOf(world, Detail),
        nodeEntities: entitiesOf(world, NodeRef),
        links: columnsOf(world, Link),
        points: columnsOf(world, Point),
        faces: columnsOf(world, Face),
        edges: columnsOf(world, OutlineEdge),
        neighbours: columnsOf(world, Neighbour),
        bvNodes: columnsOf(world, BvNode),
        tilePositions: columnsOf(world, TilePosition),
        tileBounds: columnsOf(world, TileBounds),
        tileRows: columnsOf(world, TileRows),
        tileSources: columnsOf(world, TileSource),
        tilePolys: columnsOf(world, TilePoly),
        tileEntities: entitiesOf(world, TilePosition),
        tileRow: rowsByEntity(world, TilePosition),
        grid: world.get(TileGrid)!,
        searches: columnsOf(world, Search),
        pathGoals: columnsOf(world, PathGoal),
        searchEntities: entitiesOf(world, Search),
        searchRow: rowsByEntity(world, Search),
        visits: columnsOf(world, Visit),
        open: columnsOf(world, OpenVisit),
        slots: columnsOf(world, VisitSlot),
        openings: columnsOf(world, Opening),
        found: columnsOf(world, FoundTile),
        scratch: world.get(QueryScratch)!,
        loops: null,
        makeLoops,
    };
    navMeshes.set(world, navMesh);
    if (world === lastKey) lastNavMesh = navMesh;
    return navMesh;
}
