#include "physics/shape.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ---------------------------------------------------------------- */
/* Building                                                           */
/* ---------------------------------------------------------------- */

void shape_init(Shape *shape, Vec3 cellSize)
{
    memset(shape, 0, sizeof(*shape));
    shape->cellSize = cellSize;
}

static ShapePart *add_part(Shape *shape, ShapeKind kind, Vec3 center, Quat orientation,
                           PhysicsMaterialId material)
{
    if (shape->count >= SHAPE_MAX_PARTS)
        return NULL;

    ShapePart *part = &shape->parts[shape->count++];

    memset(part, 0, sizeof(*part));
    part->kind = kind;
    part->center = center;
    part->orientation = orientation;
    part->material = material;

    return part;
}

int shape_box(Shape *shape, Vec3 center, Vec3 size, Quat orientation, PhysicsMaterialId material)
{
    ShapePart *part = add_part(shape, SHAPE_BOX, center, orientation, material);

    if (part == NULL)
        return -1;

    part->halfSize = vec3_scale(size, 0.5f);

    return shape->count - 1;
}

int shape_cylinder(Shape *shape, Vec3 center, float radius, float length, Quat orientation,
                   PhysicsMaterialId material)
{
    ShapePart *part = add_part(shape, SHAPE_CYLINDER, center, orientation, material);

    if (part == NULL)
        return -1;

    part->radius = radius;
    part->halfLength = 0.5f * length;

    return shape->count - 1;
}

int shape_sphere(Shape *shape, Vec3 center, float radius, PhysicsMaterialId material)
{
    ShapePart *part = add_part(shape, SHAPE_SPHERE, center, quat_identity(), material);

    if (part == NULL)
        return -1;

    part->radius = radius;

    return shape->count - 1;
}

int shape_profile(Shape *shape, Vec3 center, const float *xy, int pointCount, float length,
                  Quat orientation, PhysicsMaterialId material)
{
    if (pointCount < 3 || pointCount > SHAPE_MAX_POINTS)
        return -1;

    ShapePart *part = add_part(shape, SHAPE_PROFILE, center, orientation, material);

    if (part == NULL)
        return -1;

    part->pointCount = pointCount;
    part->halfLength = 0.5f * length;
    memcpy(part->points, xy, sizeof(float) * 2 * (size_t)pointCount);

    return shape->count - 1;
}

int shape_i_beam(Shape *shape, Vec3 center, float height, float width, float web, float flange,
                 float length, Quat orientation, PhysicsMaterialId material)
{
    float h = 0.5f * height;
    float w = 0.5f * width;
    float t = 0.5f * web;
    float f = flange;

    /* Counter-clockwise, starting at the bottom left. */
    const float xy[24] = {
        -w, -h,   w, -h,   w, -h + f,   t, -h + f,   t, h - f,   w, h - f,
         w,  h,  -w,  h,  -w,  h - f,  -t,  h - f,  -t, -h + f, -w, -h + f
    };

    return shape_profile(shape, center, xy, 12, length, orientation, material);
}

void shape_subtract(Shape *shape, int part)
{
    if (part >= 0 && part < shape->count)
        shape->parts[part].subtract = true;
}

/* ---------------------------------------------------------------- */
/* Distances                                                          */
/* ---------------------------------------------------------------- */

static Vec3 to_local(const ShapePart *part, Vec3 point)
{
    Quat inverse = {-part->orientation.x, -part->orientation.y, -part->orientation.z, part->orientation.w};

    return quat_rotate(inverse, vec3_sub(point, part->center));
}

/* Exact signed distance of a 2D polygon (negative inside). */
static float polygon_distance(const float *xy, int count, float px, float py)
{
    float best = 1.0e30f;
    bool inside = false;

    for (int i = 0, j = count - 1; i < count; j = i++)
    {
        float ax = xy[2 * j], ay = xy[2 * j + 1];
        float bx = xy[2 * i], by = xy[2 * i + 1];
        float ex = bx - ax, ey = by - ay;
        float wx = px - ax, wy = py - ay;
        float length2 = ex * ex + ey * ey;
        float s = length2 > 0.0f ? fminf(fmaxf((wx * ex + wy * ey) / length2, 0.0f), 1.0f) : 0.0f;
        float dx = wx - ex * s, dy = wy - ey * s;

        best = fminf(best, dx * dx + dy * dy);

        /* Crossing number. */
        if ((ay > py) != (by > py) && px < ax + (py - ay) * ex / ey)
            inside = !inside;
    }

    float d = sqrtf(best);

    return inside ? -d : d;
}

/* Signed distance to an extrusion: combine the 2D distance and the caps. */
static float extrusion(float planar, float axial)
{
    float ox = fmaxf(planar, 0.0f), oy = fmaxf(axial, 0.0f);

    return fminf(fmaxf(planar, axial), 0.0f) + sqrtf(ox * ox + oy * oy);
}

static float part_distance(const ShapePart *part, Vec3 point)
{
    Vec3 p = to_local(part, point);

    switch (part->kind)
    {
        case SHAPE_BOX:
        {
            Vec3 q = vec3(fabsf(p.x) - part->halfSize.x, fabsf(p.y) - part->halfSize.y,
                          fabsf(p.z) - part->halfSize.z);
            Vec3 outside = vec3(fmaxf(q.x, 0.0f), fmaxf(q.y, 0.0f), fmaxf(q.z, 0.0f));

            return vec3_length(outside) + fminf(fmaxf(q.x, fmaxf(q.y, q.z)), 0.0f);
        }

        case SHAPE_CYLINDER:
            return extrusion(sqrtf(p.x * p.x + p.z * p.z) - part->radius, fabsf(p.y) - part->halfLength);

        case SHAPE_SPHERE:
            return vec3_length(p) - part->radius;

        case SHAPE_PROFILE:
            return extrusion(polygon_distance(part->points, part->pointCount, p.x, p.y),
                             fabsf(p.z) - part->halfLength);
    }

    return 1.0e30f;
}

float shape_distance(const Shape *shape, Vec3 point)
{
    float solid = 1.0e30f;

    for (int i = 0; i < shape->count; ++i)
    {
        const ShapePart *part = &shape->parts[i];
        float d = part_distance(part, point);

        solid = part->subtract ? fmaxf(solid, -d) : fminf(solid, d);
    }

    return solid;
}

PhysicsMaterialId shape_material(const Shape *shape, Vec3 point)
{
    PhysicsMaterialId material = PHYSICS_MATERIAL_STEEL;
    float nearest = 1.0e30f;
    bool found = false;

    for (int i = 0; i < shape->count; ++i)
    {
        const ShapePart *part = &shape->parts[i];

        if (part->subtract)
            continue;

        float d = part_distance(part, point);

        if (d <= 0.0f)
        {
            material = part->material;
            found = true;
        }
        else if (!found && d < nearest)
        {
            nearest = d;
            material = part->material;
        }
    }

    return material;
}

/* Bounding box of the added parts (conservative: rotated bounding spheres per axis). */
static void shape_bounds(const Shape *shape, Vec3 *lower, Vec3 *upper)
{
    *lower = vec3(1e30f, 1e30f, 1e30f);
    *upper = vec3(-1e30f, -1e30f, -1e30f);

    for (int i = 0; i < shape->count; ++i)
    {
        const ShapePart *part = &shape->parts[i];

        if (part->subtract)
            continue;

        Vec3 half;

        switch (part->kind)
        {
            case SHAPE_BOX:      half = part->halfSize; break;
            case SHAPE_CYLINDER: half = vec3(part->radius, part->halfLength, part->radius); break;
            case SHAPE_SPHERE:   half = vec3(part->radius, part->radius, part->radius); break;
            default:
            {
                float mx = 0.0f, my = 0.0f;

                for (int k = 0; k < part->pointCount; ++k)
                {
                    mx = fmaxf(mx, fabsf(part->points[2 * k]));
                    my = fmaxf(my, fabsf(part->points[2 * k + 1]));
                }

                half = vec3(mx, my, part->halfLength);
                break;
            }
        }

        /* Rotate the 8 corners of the local box. */
        for (int c = 0; c < 8; ++c)
        {
            Vec3 corner = vec3(c & 1 ? half.x : -half.x, c & 2 ? half.y : -half.y, c & 4 ? half.z : -half.z);
            Vec3 world = vec3_add(part->center, quat_rotate(part->orientation, corner));

            *lower = vec3(fminf(lower->x, world.x), fminf(lower->y, world.y), fminf(lower->z, world.z));
            *upper = vec3(fmaxf(upper->x, world.x), fmaxf(upper->y, world.y), fmaxf(upper->z, world.z));
        }
    }
}

double shape_volume_estimate(const Shape *shape, int samples)
{
    Vec3 lower, upper;

    shape_bounds(shape, &lower, &upper);

    Vec3 size = vec3_sub(upper, lower);
    long inside = 0;

    for (int k = 0; k < samples; ++k)
        for (int j = 0; j < samples; ++j)
            for (int i = 0; i < samples; ++i)
            {
                Vec3 p = vec3(lower.x + size.x * ((float)i + 0.5f) / (float)samples,
                              lower.y + size.y * ((float)j + 0.5f) / (float)samples,
                              lower.z + size.z * ((float)k + 0.5f) / (float)samples);

                if (shape_distance(shape, p) <= 0.0f)
                    inside++;
            }

    return (double)inside / ((double)samples * samples * samples) * (double)size.x * size.y * size.z;
}

/* ---------------------------------------------------------------- */
/* Meshing                                                            */
/* ---------------------------------------------------------------- */

static float signed_volume(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
{
    return vec3_dot(vec3_sub(b, a), vec3_cross(vec3_sub(c, a), vec3_sub(d, a))) / 6.0f;
}

typedef struct
{
    int key[3];             /* sorted node indices */
    int tri[3];             /* oriented outward    */
    int count;

} Face;

static int compare_faces(const void *a, const void *b)
{
    const Face *fa = a, *fb = b;

    for (int k = 0; k < 3; ++k)
        if (fa->key[k] != fb->key[k])
            return fa->key[k] < fb->key[k] ? -1 : 1;

    return 0;
}

static Vec3 distance_gradient(const Shape *shape, Vec3 p, float h)
{
    Vec3 g = vec3(shape_distance(shape, vec3(p.x + h, p.y, p.z)) - shape_distance(shape, vec3(p.x - h, p.y, p.z)),
                  shape_distance(shape, vec3(p.x, p.y + h, p.z)) - shape_distance(shape, vec3(p.x, p.y - h, p.z)),
                  shape_distance(shape, vec3(p.x, p.y, p.z + h)) - shape_distance(shape, vec3(p.x, p.y, p.z - h)));
    float length = vec3_length(g);

    return length > 0.0f ? vec3_scale(g, 1.0f / length) : vec3(0, 0, 0);
}

bool shape_mesh(const Shape *shape, TetMesh *mesh)
{
    memset(mesh, 0, sizeof(*mesh));

    if (shape->count == 0)
        return false;

    Vec3 lower, upper;

    shape_bounds(shape, &lower, &upper);

    Vec3 cell = shape->cellSize;
    int n[3] = {
        (int)lroundf((upper.x - lower.x) / cell.x),
        (int)lroundf((upper.y - lower.y) / cell.y),
        (int)lroundf((upper.z - lower.z) / cell.z)
    };

    for (int a = 0; a < 3; ++a)
        if (n[a] < 1)
            n[a] = 1;

    /* The grid spans the bounding box exactly: faces of boxes and profiles fall on grid planes. */
    cell = vec3((upper.x - lower.x) / (float)n[0], (upper.y - lower.y) / (float)n[1], (upper.z - lower.z) / (float)n[2]);

    /* Centre the grid on the bounding box. */
    Vec3 origin = vec3(0.5f * (lower.x + upper.x) - 0.5f * (float)n[0] * cell.x,
                       0.5f * (lower.y + upper.y) - 0.5f * (float)n[1] * cell.y,
                       0.5f * (lower.z + upper.z) - 0.5f * (float)n[2] * cell.z);

    int px = n[0] + 1, py = n[1] + 1, pz = n[2] + 1;
    size_t cells = (size_t)n[0] * (size_t)n[1] * (size_t)n[2];
    size_t points = (size_t)px * (size_t)py * (size_t)pz;

    unsigned char *solid = calloc(cells, 1);
    int *nodeIndex = malloc(sizeof(int) * points);

    if (solid == NULL || nodeIndex == NULL)
    {
        free(solid);
        free(nodeIndex);
        return false;
    }

    int solidCells = 0;

    for (int k = 0; k < n[2]; ++k)
        for (int j = 0; j < n[1]; ++j)
            for (int i = 0; i < n[0]; ++i)
            {
                Vec3 centre = vec3(origin.x + ((float)i + 0.5f) * cell.x, origin.y + ((float)j + 0.5f) * cell.y,
                                   origin.z + ((float)k + 0.5f) * cell.z);

                if (shape_distance(shape, centre) <= 0.0f)
                {
                    solid[((size_t)k * n[1] + j) * n[0] + i] = 1;
                    solidCells++;
                }
            }

    if (solidCells == 0)
    {
        free(solid);
        free(nodeIndex);
        return false;
    }

    /* Nodes used by solid cells. */
    for (size_t p = 0; p < points; ++p)
        nodeIndex[p] = -1;

#define POINT(i, j, k) (((size_t)(k) * (size_t)py + (size_t)(j)) * (size_t)px + (size_t)(i))

    int nodeCount = 0;

    for (int k = 0; k < n[2]; ++k)
        for (int j = 0; j < n[1]; ++j)
            for (int i = 0; i < n[0]; ++i)
                if (solid[((size_t)k * n[1] + j) * n[0] + i])
                    for (int c = 0; c < 8; ++c)
                    {
                        size_t p = POINT(i + (c & 1), j + ((c >> 1) & 1), k + ((c >> 2) & 1));

                        if (nodeIndex[p] < 0)
                            nodeIndex[p] = nodeCount++;
                    }

    mesh->nodeCount = nodeCount;
    mesh->tetCount = 6 * solidCells;
    mesh->nodes = malloc(sizeof(Vec3) * (size_t)nodeCount);
    mesh->tets = malloc(sizeof(int[4]) * (size_t)mesh->tetCount);
    mesh->tetMaterial = malloc(sizeof(int) * (size_t)mesh->tetCount);

    Face *faces = malloc(sizeof(Face) * 4 * (size_t)mesh->tetCount);

    if (mesh->nodes == NULL || mesh->tets == NULL || mesh->tetMaterial == NULL || faces == NULL)
    {
        free(solid);
        free(nodeIndex);
        free(faces);
        tetmesh_free(mesh);
        return false;
    }

    for (int k = 0; k < pz; ++k)
        for (int j = 0; j < py; ++j)
            for (int i = 0; i < px; ++i)
            {
                int index = nodeIndex[POINT(i, j, k)];

                if (index >= 0)
                    mesh->nodes[index] = vec3(origin.x + (float)i * cell.x, origin.y + (float)j * cell.y,
                                              origin.z + (float)k * cell.z);
            }

    /* Kuhn subdivision (as tetmesh_box): conforming between cells. */
    static const int ORDERS[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};

    int t = 0;

    for (int k = 0; k < n[2]; ++k)
        for (int j = 0; j < n[1]; ++j)
            for (int i = 0; i < n[0]; ++i)
            {
                if (!solid[((size_t)k * n[1] + j) * n[0] + i])
                    continue;

                for (int o = 0; o < 6; ++o)
                {
                    int c[3] = {i, j, k};
                    int v[4];

                    v[0] = nodeIndex[POINT(c[0], c[1], c[2])];

                    for (int s = 0; s < 3; ++s)
                    {
                        c[ORDERS[o][s]] += 1;
                        v[s + 1] = nodeIndex[POINT(c[0], c[1], c[2])];
                    }

                    if (signed_volume(mesh->nodes[v[0]], mesh->nodes[v[1]], mesh->nodes[v[2]], mesh->nodes[v[3]]) < 0.0f)
                    {
                        int swap = v[2];
                        v[2] = v[3];
                        v[3] = swap;
                    }

                    memcpy(mesh->tets[t], v, sizeof(v));

                    Vec3 centroid = vec3_scale(vec3_add(vec3_add(mesh->nodes[v[0]], mesh->nodes[v[1]]),
                                                        vec3_add(mesh->nodes[v[2]], mesh->nodes[v[3]])), 0.25f);

                    mesh->tetMaterial[t] = (int)shape_material(shape, centroid);
                    t++;
                }
            }

#undef POINT

    free(solid);
    free(nodeIndex);

    /* Boundary faces: faces used by exactly one tetrahedron. */
    static const int FACE[4][3] = {{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}};   /* outward for det > 0 */

    int faceCount = 0;

    for (int e = 0; e < mesh->tetCount; ++e)
        for (int f = 0; f < 4; ++f)
        {
            Face *face = &faces[faceCount++];

            for (int k = 0; k < 3; ++k)
                face->tri[k] = face->key[k] = mesh->tets[e][FACE[f][k]];

            /* Sort the key. */
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2 - a; ++b)
                    if (face->key[b] > face->key[b + 1])
                    {
                        int swap = face->key[b];
                        face->key[b] = face->key[b + 1];
                        face->key[b + 1] = swap;
                    }
        }

    qsort(faces, (size_t)faceCount, sizeof(Face), compare_faces);

    mesh->triangles = malloc(sizeof(int[3]) * (size_t)faceCount);

    int triangleCount = 0;

    for (int i = 0; i < faceCount;)
    {
        int j = i + 1;

        while (j < faceCount && compare_faces(&faces[i], &faces[j]) == 0)
            ++j;

        if (j - i == 1)
            memcpy(mesh->triangles[triangleCount++], faces[i].tri, sizeof(int[3]));

        i = j;
    }

    mesh->triangleCount = triangleCount;
    free(faces);

    /*
     * Surface snapping: move boundary nodes onto the zero level set,
     * at most half a cell, never flattening an element below 10% of its
     * grid volume.
     */
    unsigned char *boundary = calloc((size_t)nodeCount, 1);
    int *adjacencyStart = calloc((size_t)nodeCount + 1, sizeof(int));
    int *adjacency = malloc(sizeof(int) * 4 * (size_t)mesh->tetCount);

    if (boundary != NULL && adjacencyStart != NULL && adjacency != NULL)
    {
        for (int f = 0; f < triangleCount; ++f)
            for (int k = 0; k < 3; ++k)
                boundary[mesh->triangles[f][k]] = 1;

        for (int e = 0; e < mesh->tetCount; ++e)
            for (int k = 0; k < 4; ++k)
                adjacencyStart[mesh->tets[e][k] + 1]++;

        for (int i = 0; i < nodeCount; ++i)
            adjacencyStart[i + 1] += adjacencyStart[i];

        int *cursor = malloc(sizeof(int) * (size_t)nodeCount);

        memcpy(cursor, adjacencyStart, sizeof(int) * (size_t)nodeCount);

        for (int e = 0; e < mesh->tetCount; ++e)
            for (int k = 0; k < 4; ++k)
                adjacency[cursor[mesh->tets[e][k]]++] = e;

        free(cursor);

        float gridVolume = cell.x * cell.y * cell.z / 6.0f;
        float maxMove = 0.5f * fminf(cell.x, fminf(cell.y, cell.z));
        float step = 0.05f * fminf(cell.x, fminf(cell.y, cell.z));

        for (int pass = 0; pass < 6; ++pass)
            for (int i = 0; i < nodeCount; ++i)
            {
                if (!boundary[i])
                    continue;

                Vec3 p = mesh->nodes[i];
                float d = shape_distance(shape, p);
                Vec3 g = distance_gradient(shape, p, step);
                float move = fminf(fmaxf(-d, -maxMove), maxMove);

                for (int attempt = 0; attempt < 4 && fabsf(move) > 1e-7f; ++attempt, move *= 0.5f)
                {
                    mesh->nodes[i] = vec3_madd(p, g, move);

                    bool ok = true;

                    for (int a = adjacencyStart[i]; a < adjacencyStart[i + 1] && ok; ++a)
                    {
                        const int *v = mesh->tets[adjacency[a]];

                        ok = signed_volume(mesh->nodes[v[0]], mesh->nodes[v[1]], mesh->nodes[v[2]],
                                           mesh->nodes[v[3]]) > 0.1f * gridVolume;
                    }

                    if (ok)
                        break;

                    mesh->nodes[i] = p;
                }
            }
    }

    free(boundary);
    free(adjacencyStart);
    free(adjacency);

    return true;
}
