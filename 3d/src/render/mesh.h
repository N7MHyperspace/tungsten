#ifndef TUNGSTEN_MESH_H
#define TUNGSTEN_MESH_H

#include <stdbool.h>

#include "core/math3d.h"

/*
 * Triangle meshes: built on the CPU with MeshBuilder, then uploaded to
 * the GPU as a Mesh. Meshes can be updated every frame (soft bodies).
 */

typedef struct
{
    float position[3];
    float normal[3];
    float color[3];     /* linear RGB 0..1                          */
    float grid;         /* 1 draws the 1 m reference grid, 0 not    */

} Vertex;

typedef struct
{
    Vertex *vertices;
    int count;
    int capacity;

} MeshBuilder;

typedef struct
{
    unsigned int vertexArray;
    unsigned int vertexBuffer;
    int vertexCount;
    int capacity;

} Mesh;

void mesh_builder_init(MeshBuilder *builder);
void mesh_builder_free(MeshBuilder *builder);
void mesh_builder_clear(MeshBuilder *builder);

void mesh_builder_add_triangle(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c,
    Vec3 color,
    float grid
);

/* Triangle with a colour per corner (flat normal). */
void mesh_builder_add_triangle_colors(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c,
    Vec3 colorA, Vec3 colorB, Vec3 colorC
);

/* Quad a-b-c-d, counter-clockwise when seen from the front. */
void mesh_builder_add_quad(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c, Vec3 d,
    Vec3 color,
    float grid
);

/* Axis-aligned box seen from outside. */
void mesh_builder_add_box(
    MeshBuilder *builder,
    Vec3 center,
    Vec3 halfSize,
    Vec3 color
);

/* Uploads (or re-uploads) the builder's triangles. */
bool mesh_upload(Mesh *mesh, const MeshBuilder *builder);
void mesh_destroy(Mesh *mesh);

#endif
