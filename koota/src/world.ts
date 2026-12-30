import { createWorld as createKootaWorld, type World } from 'koota';
import { Bodies, GridBodies, NearbyBodies } from './agents/traits';
import { AvoidedBodies, AvoidedWalls, Avoider, VelocitySamples } from './avoidance/traits';
import { CompactHeightfield, OpenCells, OpenSpans, SpanScratch } from './compact-heightfield/traits';
import { ContourSet, Contours, ContourVertices, OutlineVertices, RawVertices, SpanEdges } from './contours/traits';
import { subscribePathSearches } from './crowd/planning';
import { createCrowdScratch } from './crowd/scratch';
import { Crowd, CrowdScratch } from './crowd/traits';
import {
    DetailDraft,
    DetailMeshes,
    DetailPoints,
    DetailTriangles,
    DetailVertices,
    DraftEdges,
    DraftTriangles,
    EdgeSamples,
    HeightPatch,
    HeightSamples,
    HeightSeeds,
    OutlinePoints,
    PatchCells,
} from './detail-mesh/traits';
import { TiledBuild } from './generate/traits';
import { Cells, Heightfield, SlotPool, SolidSlots, SolidSpans } from './heightfield/traits';
import { Chunks, ChunkTriangles, InputTriangles } from './input-mesh/traits';
import {
    Areas,
    BvNodes,
    Details,
    Faces,
    FoundTiles,
    Links,
    NavMesh,
    Neighbours,
    NodeLinks,
    Nodes,
    OutlineEdges,
    openTables,
    Points,
    Polygons,
    RowsInUse,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
} from './nav-mesh/traits';
import {
    MergePolys,
    MergePolyVertices,
    Merges,
    MeshPolys,
    MeshPolyVertices,
    MeshVertices,
    PolygonCorners,
    PolygonTriangles,
    PolyMesh,
    VertexBuckets,
} from './poly-mesh/traits';
import { createQueryMemory } from './query/memory';
import { Openings, OpenVisits, QueryMemory, Searches, SearchPool, VisitSlots, Visits } from './query/traits';
import { DistanceLevels, Partition, RegionCounts, RegionScratch, Regions, SpanRegions } from './regions/traits';
import { SortItems } from './sorting/traits';
import { BvItems, PolyEdges, VertexEdges } from './tile-data/traits';

/** A world with the traits of every domain. An app can add its own. */
export function createWorld(): World {
    return prepareWorld(createKootaWorld());
}

/** Gives a world the traits of every domain, when it comes from somewhere else or after `world.reset()`. */
export function prepareWorld(world: World): World {
    // Building nav meshes, one tile at a time. The next build uses the memory of the last one again.
    world.add(TiledBuild);
    world.add(SortItems);
    world.add(InputTriangles, Chunks, ChunkTriangles);
    world.add(Heightfield, Cells, SolidSlots, SlotPool, SolidSpans);
    world.add(CompactHeightfield, OpenCells, OpenSpans, SpanScratch);
    world.add(Partition, SpanRegions, RegionScratch, DistanceLevels, RegionCounts, Regions);
    world.add(ContourSet, SpanEdges, Contours, ContourVertices, RawVertices, OutlineVertices);
    world.add(PolyMesh, MeshVertices, VertexBuckets, MeshPolys, MeshPolyVertices);
    world.add(PolygonCorners, PolygonTriangles, MergePolys, MergePolyVertices, Merges);
    world.add(DetailMeshes, DetailVertices, DetailTriangles);
    world.add(HeightPatch, PatchCells, HeightSeeds, HeightSamples, EdgeSamples);
    world.add(DetailDraft, DetailPoints, OutlinePoints, DraftTriangles, DraftEdges);
    world.add(BvItems, VertexEdges, PolyEdges);

    // The nav mesh
    world.add(TileGrid, RowsInUse);
    world.add(Nodes, Areas, NodeLinks, Polygons, Details, Links);
    world.add(Points, Faces, OutlineEdges, Neighbours, BvNodes);
    world.add(Tiles, TilePositions, TileBounds, TileRows, TileNodes, TileSources, FoundTiles);
    world.add(NavMesh(openTables(world)));

    // Queries on it
    world.add(SearchPool, Searches, Visits, OpenVisits, VisitSlots, Openings);
    world.add(QueryMemory(createQueryMemory(world)));

    // Its crowd
    world.add(Bodies, NearbyBodies, GridBodies);
    world.add(Crowd, CrowdScratch(createCrowdScratch()));
    world.add(Avoider, AvoidedBodies, AvoidedWalls, VelocitySamples);
    subscribePathSearches(world);
    return world;
}
