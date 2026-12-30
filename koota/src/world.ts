import { createWorld as createKootaWorld, type World } from 'koota';
import { AvoidedBodies, AvoidedWalls, Avoider, VelocitySamples } from './avoidance/traits';
import { CompactHeightfield, OpenCells, OpenSpans, SpanScratch } from './compact-heightfield/traits';
import { ContourSet, Contours, ContourVertices, OutlineVertices, RawVertices, SpanEdges } from './contours/traits';
import { subscribePathSearches } from './crowd/planning';
import { Bodies, Crowd, GridBodies, NearbyBodies, NearestWalls } from './crowd/traits';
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
import { TiledBuild, TiledBuildOptions } from './generate/traits';
import { Cells, Heightfield, SlotPool, SolidSlots, SolidSpans } from './heightfield/traits';
import { Chunks, ChunkTriangles, InputTriangles } from './input-mesh/traits';
import {
    Areas,
    BvItems,
    BvNodes,
    Details,
    Faces,
    FoundTiles,
    Links,
    Neighbours,
    NodeLinks,
    Nodes,
    NodesInUse,
    OutlineEdges,
    Points,
    PolyEdges,
    Polygons,
    RowsInUse,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileRows,
    TileSources,
    Tiles,
    TilesInUse,
    VertexEdges,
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
import { prepareSearches } from './query/memory';
import { Openings, OpenVisits, Searches, SearchesInUse, SearchPool, VisitSlots, Visits } from './query/traits';
import { DistanceLevels, Partition, RegionCounts, RegionScratch, Regions, SpanRegions } from './regions/traits';
import { SortItems } from './shared/traits';

/** A world with the traits of every domain. An app can add its own. */
export function createWorld(): World {
    return prepareWorld(createKootaWorld());
}

/** Gives a world the traits of every domain, when it comes from somewhere else or after `world.reset()`. */
export function prepareWorld(world: World): World {
    // Building nav meshes, one tile at a time. The next build uses the memory of the last one again.
    world.add(TiledBuild, TiledBuildOptions);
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

    // The nav mesh
    world.add(TileGrid, NodesInUse, TilesInUse, RowsInUse);
    world.add(Nodes, Areas, NodeLinks, Polygons, Details, Links);
    world.add(Points, Faces, OutlineEdges, Neighbours, BvNodes);
    world.add(BvItems, VertexEdges, PolyEdges);
    world.add(Tiles, TilePositions, TileBounds, TileRows, TileNodes, TileSources, FoundTiles);

    // Queries on it
    world.add(SearchPool, SearchesInUse, Searches, Visits, OpenVisits, VisitSlots, Openings);
    prepareSearches(world);

    // Its crowd
    world.add(Bodies, NearbyBodies, GridBodies, NearestWalls);
    world.add(Crowd);
    world.add(Avoider, AvoidedBodies, AvoidedWalls, VelocitySamples);
    subscribePathSearches(world);
    return world;
}
