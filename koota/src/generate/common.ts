/** The way to the 4 neighbouring cells: -x, +z, +x, -z. */
export const DIR_X = [-1, 0, 1, 0];
export const DIR_Z = [0, 1, 0, -1];

export const NULL_AREA = 0;
export const WALKABLE_AREA = 1;

/** Set on the ids of regions that belong to the border of a tile. */
export const BORDER_REGION = 0x8000;
/** The region of a polygon that was made from several ones. */
export const MULTIPLE_REGIONS = 0;

export const MAX_HEIGHT = 0xffff;

/** Marks an unused vertex slot of a polygon. */
export const NO_VERTEX = -1;
