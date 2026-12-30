import { trait } from 'koota';
import { box3 } from 'math/shapes';

/** Options for generating a nav mesh. Distances are in world units, unless noted otherwise. */
export type NavMeshOptions = {
    /**
     * The size of a voxel on the xz plane. Smaller is more precise and slower. A third to half of the agent radius is a good
     * start.
     */
    cellSize: number;
    /** The height of a voxel. */
    cellHeight: number;
    /** The radius of the agent: how far the nav mesh stays away from walls. */
    walkableRadius: number;
    /** How high a step the agent can climb. */
    walkableClimb: number;
    /** How much space the agent needs above the floor. */
    walkableHeight: number;
    /** The steepest slope the agent can walk on, in degrees. */
    walkableSlopeAngle: number;
    /** Regions with fewer voxels than this are left out, when they aren't connected to others. */
    minRegionArea: number;
    /** Regions with fewer voxels than this are merged with others where possible. */
    mergeRegionArea: number;
    /** How far simplified outlines can be from the original, in voxels. */
    maxSimplificationError: number;
    /** The longest edge along the outside of the nav mesh, in voxels. 0 for no limit. */
    maxEdgeLength: number;
    maxVerticesPerPoly: number;
    /** The distance between height samples. 0 to only triangulate the polygons. */
    detailSampleDistance: number;
    /** How far the height of the surface can be from the voxels. */
    detailSampleMaxError: number;
};

export type TiledNavMeshOptions = NavMeshOptions & {
    /** The size of a tile along both axes, in voxels. */
    tileSize: number;
};

/** The last tiled build that was completed. A local edit replaces some of its tiles, and the new ones have to fit the others. */
export const TiledBuild = trait({
    /** of all geometry */
    bounds: box3.create(),
    /** `TileGrid.revision` of the nav mesh that it made, which no nav mesh has before the first build */
    revision: -1,
});

/** The options of the last tiled build. */
export const TiledBuildOptions = trait<TiledNavMeshOptions>({
    tileSize: 0,
    cellSize: 0,
    cellHeight: 0,
    walkableRadius: 0,
    walkableClimb: 0,
    walkableHeight: 0,
    walkableSlopeAngle: 0,
    minRegionArea: 0,
    mergeRegionArea: 0,
    maxSimplificationError: 0,
    maxEdgeLength: 0,
    maxVerticesPerPoly: 0,
    detailSampleDistance: 0,
    detailSampleMaxError: 0,
});
