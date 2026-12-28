import type { Columns, Entity, ResizableTable, Trait, TraitRecord, World } from 'koota';
import type { QueryLoops } from '../query/loops';
import {
    type ColumnsOf,
    columnsOf,
    entitiesOf,
    type RowsByEntity,
    reserve,
    reserveEntities,
    rowsByEntity,
} from '../shared/tables';
import {
    Area,
    BvNodes,
    Detail,
    Faces,
    FoundTiles,
    Links,
    Neighbours,
    NodeLinks,
    NodeRef,
    Openings,
    OpenVisits,
    OutlineEdges,
    PathGoal,
    Points,
    Polygon,
    QueryScratch,
    Search,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePosition,
    TileRows,
    TileSource,
    VisitSlots,
    Visits,
} from './traits';

/**
 * The tables of the nav mesh of a world.
 *
 * This isn't data of its own. A table keeps the same object for its columns when it grows, so they only have to be looked up once
 * per world.
 */
export type NavMesh = {
    readonly world: World;

    // the traits of a node
    readonly refs: Columns<typeof NodeRef>;
    readonly areas: Columns<typeof Area>;
    readonly nodeLinks: Columns<typeof NodeLinks>;
    readonly polygons: Columns<typeof Polygon>;
    readonly details: Columns<typeof Detail>;
    readonly nodeEntities: readonly Entity[];

    readonly links: ColumnsOf<typeof Links>;
    readonly points: ColumnsOf<typeof Points>;
    readonly faces: ColumnsOf<typeof Faces>;
    readonly edges: ColumnsOf<typeof OutlineEdges>;
    readonly neighbours: ColumnsOf<typeof Neighbours>;
    readonly bvNodes: ColumnsOf<typeof BvNodes>;

    // the traits of a tile
    readonly tilePositions: Columns<typeof TilePosition>;
    readonly tileBounds: Columns<typeof TileBounds>;
    readonly tileRows: Columns<typeof TileRows>;
    readonly tileSources: Columns<typeof TileSource>;
    readonly tileNodes: ColumnsOf<typeof TileNodes>;
    readonly tileEntities: readonly Entity[];
    readonly tileRow: RowsByEntity;
    readonly grid: TraitRecord<typeof TileGrid>;

    // the traits of a search
    readonly searches: Columns<typeof Search>;
    readonly pathGoals: Columns<typeof PathGoal>;
    readonly searchEntities: readonly Entity[];
    readonly searchRow: RowsByEntity;

    readonly visits: ColumnsOf<typeof Visits>;
    readonly open: ColumnsOf<typeof OpenVisits>;
    readonly slots: ColumnsOf<typeof VisitSlots>;
    readonly openings: ColumnsOf<typeof Openings>;
    readonly found: ColumnsOf<typeof FoundTiles>;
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
 * Makes sure that a table of the nav mesh has at least `count` rows. More rows can replace the arrays in the columns, so this
 * forgets the loops that the queries made for them. Everything that adds rows has to go through this or `reserveNavMeshEntities`.
 */
export function reserveTable(navMesh: NavMesh, trait: Trait, count: number) {
    if (reserve(navMesh.world.get(trait) as ResizableTable, count)) navMesh.loops = null;
}

/** Like `reserveTable`, for the nodes, the tiles and the searches. */
export function reserveNavMeshEntities(navMesh: NavMesh, count: number, ...traits: Trait[]) {
    if (reserveEntities(navMesh.world, count, ...traits)) navMesh.loops = null;
}

/** Looks up the tables. There has to be a node, a tile and a search. `makeLoops` is the one of the queries. */
export function openTables(world: World, makeLoops: (world: World) => QueryLoops): NavMesh {
    const navMesh: NavMesh = {
        world,
        refs: columnsOf(world, NodeRef),
        areas: columnsOf(world, Area),
        nodeLinks: columnsOf(world, NodeLinks),
        polygons: columnsOf(world, Polygon),
        details: columnsOf(world, Detail),
        nodeEntities: entitiesOf(world, NodeRef),
        links: world.get(Links)!.columns,
        points: world.get(Points)!.columns,
        faces: world.get(Faces)!.columns,
        edges: world.get(OutlineEdges)!.columns,
        neighbours: world.get(Neighbours)!.columns,
        bvNodes: world.get(BvNodes)!.columns,
        tilePositions: columnsOf(world, TilePosition),
        tileBounds: columnsOf(world, TileBounds),
        tileRows: columnsOf(world, TileRows),
        tileSources: columnsOf(world, TileSource),
        tileNodes: world.get(TileNodes)!.columns,
        tileEntities: entitiesOf(world, TilePosition),
        tileRow: rowsByEntity(world, TilePosition),
        grid: world.get(TileGrid)!,
        searches: columnsOf(world, Search),
        pathGoals: columnsOf(world, PathGoal),
        searchEntities: entitiesOf(world, Search),
        searchRow: rowsByEntity(world, Search),
        visits: world.get(Visits)!.columns,
        open: world.get(OpenVisits)!.columns,
        slots: world.get(VisitSlots)!.columns,
        openings: world.get(Openings)!.columns,
        found: world.get(FoundTiles)!.columns,
        scratch: world.get(QueryScratch)!,
        loops: null,
        makeLoops,
    };
    navMeshes.set(world, navMesh);
    if (world === lastKey) lastNavMesh = navMesh;
    return navMesh;
}
