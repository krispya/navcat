// Generating nav meshes

// Crowds
export { crowdActions, isAgentAtTarget, updateCrowd } from './crowd/crowd';
export {
    Agent,
    AgentOrder,
    Corners,
    Corridor,
    Crossing,
    Crowd,
    Following,
    Idle,
    Locomotion,
    Lost,
    Motion,
    Navigation,
    ObstacleAvoidance,
    OffNavMesh,
    PathFilter,
    Requested,
    Separation,
    Steered,
    Target,
    Waiting,
    Walking,
} from './crowd/traits';
export * from './generate/areas';
export * from './generate/chunky-tri-mesh';
export { BORDER_REGION, MULTIPLE_REGIONS, NO_VERTEX, NULL_AREA, WALKABLE_AREA } from './generate/common';
export { buildCompactHeightfield } from './generate/compact-heightfield';
export { buildContours, type ContourTessellation } from './generate/contours';
export * from './generate/filters';
export { addSpan, calculateGridSize, createHeightfield, sortSpans } from './generate/heightfield';
export * from './generate/input-mesh';
export { clearLogs } from './generate/logs';
export * from './generate/merge-positions';
export { generateSoloNavMesh, generateTiledNavMesh, type NavMeshOptions, type TiledNavMeshOptions } from './generate/nav-mesh';
export { buildPolyMesh } from './generate/poly-mesh';
export { buildPolyMeshDetail } from './generate/poly-mesh-detail';
export * from './generate/rasterize-shapes';
export * from './generate/rasterize-triangles';
export { buildDistanceField, buildLayerRegions, buildRegions, buildRegionsMonotone } from './generate/regions';
export * from './generate/tile-polys';
export * from './generate/traits';
// Nav meshes
export {
    addOffMeshConnection,
    type OffMeshConnectionParams,
    removeOffMeshConnection,
    updateOffMeshConnection,
} from './nav-mesh/connections';
export { addTile, createNavMesh, getArea, getFlags, isPoly, isValid, removeTile, setArea, setFlags } from './nav-mesh/nav-mesh';
export { NO_REF } from './nav-mesh/nodes';
export {
    createTile,
    DETAIL_EDGE_BOUNDARY,
    EXTERNAL_EDGE,
    type TileData,
    type TileDetail,
    type TileParams,
    type TilePolys,
} from './nav-mesh/tile';
// The traits of the nav mesh and the states of the entities in it
export {
    Areas,
    Attached,
    Attachment,
    Complete,
    Detached,
    Details,
    Failed,
    InProgress,
    Links,
    Node,
    NodeLinks,
    Nodes,
    OffMeshConnection,
    PartOf,
    PathSearch,
    Polygons,
    Ready,
    SearchState,
    Tile,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileSources,
    Tiles,
    Unreachable,
} from './nav-mesh/traits';
// Queries
export {
    type ClosestPoint,
    createClosestPoint,
    createNearestPoly,
    findNearestPoly,
    getClosestPointOnPoly,
    getClosestPointOnPolyBoundary,
    getPolyHeight,
    getPortalPoints,
    type NearestPoly,
    queryPolygons,
} from './query/closest';
export { ANY_FILTER, createFilter, DEFAULT_FILTER, type QueryFilter } from './query/filter';
export { type FloodFill, floodFill } from './query/flood-fill';
export { createWallSegments, findLocalNeighbourhood, getWallSegments, type WallSegments } from './query/neighbourhood';
export { createNodePath, findNodePath, type NodePath } from './query/node-path';
export { createPath, findPath, findSmoothPath, type Path, type PathError, type SmoothPathOptions } from './query/path';
export { findRandomPoint, findRandomPointAroundCircle, type Random } from './query/random';
export { createRaycastResult, type RaycastResult, raycast, raycastWithCosts } from './query/raycast';
export {
    finishPartialSearch,
    finishSlicedSearch,
    releaseSlicedSearch,
    startSlicedSearch,
    takeSlicedSearch,
    updateSlicedSearch,
} from './query/sliced-search';
export {
    type Crossings,
    createStraightPath,
    findStraightPath,
    type PathPoints,
    POINT_END,
    POINT_OFF_MESH,
    readPoint,
    type StraightPath,
    type StraightPathOptions,
} from './query/straight-path';
export { createSurfaceMove, moveAlongSurface, type SurfaceMove } from './query/surface';
export { createRefList, type RefList, refsToArray, setRefs } from './shared/lists';
