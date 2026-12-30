// Crowds
export { crowdActions } from './crowd/actions';
export { isAgentAtTarget } from './crowd/corridor';
export { updateCrowd } from './crowd/schedule';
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
// Generating nav meshes
export { generateActions } from './generate/actions';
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
export { buildPolyMesh } from './generate/poly-mesh';
export { buildPolyMeshDetail } from './generate/poly-mesh-detail';
export * from './generate/rasterize-shapes';
export * from './generate/rasterize-triangles';
export { buildDistanceField, buildLayerRegions, buildRegions, buildRegionsMonotone } from './generate/regions';
export * from './generate/tile-polys';
export * from './generate/traits';
// Nav meshes
export { navMeshActions, type OffMeshConnectionParams } from './nav-mesh/actions';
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
} from './nav-mesh/closest';
export { ANY_FILTER, createFilter, DEFAULT_FILTER, type QueryFilter } from './nav-mesh/filter';
export { getArea, getFlags, isPoly, isValid } from './nav-mesh/nav-mesh';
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
export {
    Areas,
    Attached,
    Attachment,
    Detached,
    Details,
    Links,
    Node,
    NodeLinks,
    Nodes,
    OffMeshConnection,
    PartOf,
    Polygons,
    Tile,
    TileBounds,
    TileGrid,
    TileNodes,
    TilePositions,
    TileSources,
    Tiles,
} from './nav-mesh/traits';
// Queries
export { queryActions } from './query/actions';
export { type FloodFill, floodFill } from './query/flood-fill';
export { createWallSegments, findLocalNeighbourhood, getWallSegments, type WallSegments } from './query/neighbourhood';
export { createNodePath, findNodePath, type NodePath } from './query/node-path';
export { createPath, findPath, findSmoothPath, type Path, type PathError, type SmoothPathOptions } from './query/path';
export { findRandomPoint, findRandomPointAroundCircle, type Random } from './query/random';
export { createRaycastResult, type RaycastResult, raycast, raycastWithCosts } from './query/raycast';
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
export { Complete, Failed, InProgress, PathSearch, Ready, SearchState, Unreachable } from './query/traits';
export { createNavMesh } from './setup';
export { createRefList, type RefList, refsToArray, setRefs } from './shared/lists';
