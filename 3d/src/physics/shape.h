#ifndef TUNGSTEN_SHAPE_H
#define TUNGSTEN_SHAPE_H

#include <stdbool.h>

#include "core/math3d.h"
#include "physics/material.h"
#include "physics/tetmesh.h"

/*
 * Geometry builder: solid shapes for physics bodies.
 *
 * A shape is a list of parts. Each part is a signed-distance primitive
 * (box, cylinder, sphere, extruded 2D profile) placed in the shape's own
 * frame, with a material, that is added to or subtracted from the solid.
 * Later added parts override the material of earlier ones where they
 * overlap (battery terminals in a battery case).
 *
 *     Shape s;
 *     shape_init(&s, vec3(0.01f, 0.01f, 0.01f));             cell size per axis
 *     shape_box(&s, vec3(0, 0, 0), vec3(0.151f, 0.094f, 0.065f), quat_identity(),
 *               PHYSICS_MATERIAL_POLYPROPYLENE);
 *     shape_cylinder(&s, vec3(0.05f, 0.052f, 0), 0.006f, 0.02f, quat_identity(),
 *                    PHYSICS_MATERIAL_LEAD);
 *     TetMesh mesh;
 *     shape_mesh(&s, &mesh);
 *
 * Meshing fills a regular grid with 6 tetrahedra per solid cell (Kuhn
 * subdivision, conforming between cells), assigns each tetrahedron the
 * material at its centre, then moves the surface nodes onto the true
 * surface (refusing moves that would flatten or invert an element), so
 * round shapes are round and volumes match.
 *
 * Units: m. Cylinders run along their local y axis; profiles are drawn in
 * the local xy plane and extruded along local z.
 */

#define SHAPE_MAX_PARTS 16
#define SHAPE_MAX_POINTS 16

typedef enum
{
    SHAPE_BOX,
    SHAPE_CYLINDER,
    SHAPE_SPHERE,
    SHAPE_PROFILE

} ShapeKind;

typedef struct
{
    ShapeKind kind;
    bool subtract;

    Vec3 center;
    Quat orientation;

    Vec3 halfSize;          /* box                                   */
    float radius;           /* cylinder, sphere                      */
    float halfLength;       /* cylinder (along y), profile (along z) */

    int pointCount;         /* profile: counter-clockwise polygon    */
    float points[2 * SHAPE_MAX_POINTS];

    PhysicsMaterialId material;

} ShapePart;

typedef struct Shape
{
    ShapePart parts[SHAPE_MAX_PARTS];
    int count;

    Vec3 cellSize;          /* grid spacing per axis, m */

} Shape;

void shape_init(Shape *shape, Vec3 cellSize);

/* Each returns the part index, or -1 when the shape is full. */
int shape_box(Shape *shape, Vec3 center, Vec3 size, Quat orientation, PhysicsMaterialId material);
int shape_cylinder(Shape *shape, Vec3 center, float radius, float length, Quat orientation,
                   PhysicsMaterialId material);
int shape_sphere(Shape *shape, Vec3 center, float radius, PhysicsMaterialId material);
int shape_profile(Shape *shape, Vec3 center, const float *xy, int pointCount, float length,
                  Quat orientation, PhysicsMaterialId material);

/* Standard I-beam profile (height, flange width, web and flange thickness). */
int shape_i_beam(Shape *shape, Vec3 center, float height, float width, float web, float flange,
                 float length, Quat orientation, PhysicsMaterialId material);

/* Turns a part into a cut (removes material). */
void shape_subtract(Shape *shape, int part);

/* Signed distance to the solid (negative inside), m. */
float shape_distance(const Shape *shape, Vec3 point);

/* Material at a point (the last added part containing it, or the nearest). */
PhysicsMaterialId shape_material(const Shape *shape, Vec3 point);

/* Exact volume, estimated by fine sampling (for tests), m^3. */
double shape_volume_estimate(const Shape *shape, int samplesPerAxis);

/*
 * Tetrahedral mesh of the solid. mesh->tetMaterial is set. Nodes are in
 * the shape's frame (not centred). Returns false on failure or an empty
 * shape.
 */
bool shape_mesh(const Shape *shape, TetMesh *mesh);

#endif
