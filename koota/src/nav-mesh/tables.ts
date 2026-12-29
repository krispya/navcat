import type { TraitRecord, World } from 'koota';
import type { ColumnsOf } from '../shared/tables';
import {
    Areas,
    BvNodes,
    Details,
    Faces,
    FoundTiles,
    Links,
    Neighbours,
    NodeLinks,
    Nodes,
    Openings,
    OpenVisits,
    OutlineEdges,
    Points,
    Polygons,
    QueryScratch,
    Searches,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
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

    // the tables of the nodes
    readonly nodes: ColumnsOf<typeof Nodes>;
    readonly areas: ColumnsOf<typeof Areas>;
    readonly nodeLinks: ColumnsOf<typeof NodeLinks>;
    readonly polygons: ColumnsOf<typeof Polygons>;
    readonly details: ColumnsOf<typeof Details>;

    readonly links: ColumnsOf<typeof Links>;
    readonly points: ColumnsOf<typeof Points>;
    readonly faces: ColumnsOf<typeof Faces>;
    readonly edges: ColumnsOf<typeof OutlineEdges>;
    readonly neighbours: ColumnsOf<typeof Neighbours>;
    readonly bvNodes: ColumnsOf<typeof BvNodes>;

    // the tables of the tiles
    readonly tiles: ColumnsOf<typeof Tiles>;
    readonly tilePositions: ColumnsOf<typeof TilePositions>;
    readonly tileBounds: ColumnsOf<typeof TileBounds>;
    readonly tileRows: ColumnsOf<typeof TileRows>;
    readonly tileSources: ColumnsOf<typeof TileSources>;
    readonly tileNodes: ColumnsOf<typeof TileNodes>;
    readonly grid: TraitRecord<typeof TileGrid>;

    // the tables of the searches
    readonly searches: ColumnsOf<typeof Searches>;
    readonly visits: ColumnsOf<typeof Visits>;
    readonly open: ColumnsOf<typeof OpenVisits>;
    readonly slots: ColumnsOf<typeof VisitSlots>;
    readonly openings: ColumnsOf<typeof Openings>;
    readonly found: ColumnsOf<typeof FoundTiles>;
    readonly scratch: QueryScratch;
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

/** Look up the live column objects once for this nav mesh. */
export function openTables(world: World): NavMesh {
    const navMesh: NavMesh = {
        world,
        nodes: world.get(Nodes)!.columns,
        areas: world.get(Areas)!.columns,
        nodeLinks: world.get(NodeLinks)!.columns,
        polygons: world.get(Polygons)!.columns,
        details: world.get(Details)!.columns,
        links: world.get(Links)!.columns,
        points: world.get(Points)!.columns,
        faces: world.get(Faces)!.columns,
        edges: world.get(OutlineEdges)!.columns,
        neighbours: world.get(Neighbours)!.columns,
        bvNodes: world.get(BvNodes)!.columns,
        tiles: world.get(Tiles)!.columns,
        tilePositions: world.get(TilePositions)!.columns,
        tileBounds: world.get(TileBounds)!.columns,
        tileRows: world.get(TileRows)!.columns,
        tileSources: world.get(TileSources)!.columns,
        tileNodes: world.get(TileNodes)!.columns,
        grid: world.get(TileGrid)!,
        searches: world.get(Searches)!.columns,
        visits: world.get(Visits)!.columns,
        open: world.get(OpenVisits)!.columns,
        slots: world.get(VisitSlots)!.columns,
        openings: world.get(Openings)!.columns,
        found: world.get(FoundTiles)!.columns,
        scratch: world.get(QueryScratch)!,
    };
    navMeshes.set(world, navMesh);
    if (world === lastKey) lastNavMesh = navMesh;
    return navMesh;
}
