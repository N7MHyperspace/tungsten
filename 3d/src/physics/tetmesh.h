#ifndef TUNGSTEN_TETMESH_H
#define TUNGSTEN_TETMESH_H

#include <stdbool.h>

#include "core/math3d.h"

/*
 * Tetrahedral meshes for soft bodies.
 *
 * A box is divided into a grid of cells, each split into 6 tetrahedra
 * along its main diagonal (Kuhn subdivision). Because every cell uses
 * the same diagonal, neighbouring cells share faces exactly
 * (conforming mesh). The boundary is a closed triangle surface with
 * outward winding that uses the same face diagonals as the tetrahedra.
 */

typedef struct TetMesh
{
    int nodeCount;
    Vec3 *nodes;            /* rest positions, centred on the origin   */

    int tetCount;
    int (*tets)[4];         /* positively oriented: det(Dm) > 0         */

    int triangleCount;
    int (*triangles)[3];    /* boundary, counter-clockwise from outside */

    int *tetMaterial;       /* PhysicsMaterialId per tet, or NULL       */

} TetMesh;

/*
 * Box of half extents `halfSize`, with cells no larger than
 * `cellSize` (at least one cell per axis).
 */
bool tetmesh_box(Vec3 halfSize, float cellSize, TetMesh *mesh);

void tetmesh_free(TetMesh *mesh);

#endif
