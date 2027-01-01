// The data of a build. None of it is in a world: every step takes what it reads and what it fills.

import { createCompactHeightfield } from '../compact-heightfield/data';
import { createContourSet } from '../contours/data';
import { createDetailMesh } from '../detail-mesh/data';
import { createHeightfield } from '../heightfield/data';
import { createInputMesh } from '../input-mesh/data';
import { createPolyMesh } from '../poly-mesh/data';
import { createPartition } from '../regions/data';

/**
 * What the steps of a build work on, from the triangles of a scene to the meshes of a tile. A build leaves its results here, and
 * the next one uses the memory again.
 */
export function createBuild() {
    return {
        inputMesh: createInputMesh(),
        heightfield: createHeightfield(),
        compact: createCompactHeightfield(),
        partition: createPartition(),
        contourSet: createContourSet(),
        polyMesh: createPolyMesh(),
        detail: createDetailMesh(),
    };
}

export type Build = ReturnType<typeof createBuild>;
