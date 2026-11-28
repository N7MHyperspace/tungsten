#include "physics/collision.h"

#include <stdlib.h>
#include <string.h>

#include "physics/contact_model.h"

/* Spatial hash cell size, m. */
#define CELL_SIZE 0.25f

/* Nodes deeper than this behind a surface are not pushed through it. */
#define MAX_PENETRATION 0.15f

typedef struct
{
    int cellsX, cellsY, cellsZ;
    int *heads;             /* first entry per cell, -1 = empty */
    int headCapacity;

    int *next;              /* entry linked list */
    int *triangle;          /* entry -> triangle */
    int entryCount;
    int entryCapacity;

} SpatialHash;

static SpatialHash hash;

/* Per material pair contact properties, from the contact model. */
static bool pairTableReady;
static float pairStaticFriction[PHYSICS_MATERIAL_COUNT][PHYSICS_MATERIAL_COUNT];
static float pairKineticFriction[PHYSICS_MATERIAL_COUNT][PHYSICS_MATERIAL_COUNT];
static float pairRestitution[PHYSICS_MATERIAL_COUNT][PHYSICS_MATERIAL_COUNT];

void physics_collision_shutdown(void)
{
    free(hash.heads);
    free(hash.next);
    free(hash.triangle);

    memset(&hash, 0, sizeof(hash));
}

static void build_pair_table(void)
{
    for (int a = 0; a < PHYSICS_MATERIAL_COUNT; ++a)
    {
        for (int b = 0; b < PHYSICS_MATERIAL_COUNT; ++b)
        {
            const PhysicsMaterial *ma = physics_material_get((PhysicsMaterialId)a);
            const PhysicsMaterial *mb = physics_material_get((PhysicsMaterialId)b);

            pairStaticFriction[a][b] = (float)contact_static_friction(ma, mb);
            pairKineticFriction[a][b] = (float)contact_kinetic_friction(ma, mb);
            pairRestitution[a][b] =
                (float)contact_restitution(ma, mb, CONTACT_REFERENCE_SPEED);
        }
    }

    pairTableReady = true;
}

static bool add_contact(PhysicsWorld *world, const PhysicsContact *contact)
{
    if (world->contactCount >= world->contactCapacity)
    {
        int capacity = world->contactCapacity > 0 ? 2 * world->contactCapacity : 1024;

        PhysicsContact *resized =
            realloc(world->contacts, sizeof(PhysicsContact) * (size_t)capacity);

        if (resized == NULL)
            return false;

        world->contacts = resized;
        world->contactCapacity = capacity;
    }

    world->contacts[world->contactCount++] = *contact;

    return true;
}

static void set_pair(PhysicsContact *c, PhysicsMaterialId a, PhysicsMaterialId b)
{
    c->staticFriction = pairStaticFriction[a][b];
    c->kineticFriction = pairKineticFriction[a][b];
    c->restitution = pairRestitution[a][b];
}

/* ---------------------------------------------------------------- */
/* Walls                                                              */
/* ---------------------------------------------------------------- */

static void detect_planes(PhysicsWorld *world, float dt)
{
    Vec3 lo = world->boundsMin;
    Vec3 hi = world->boundsMax;

    float thickness = world->settings.contactThickness;

    for (int i = 0; i < world->nodeCount; ++i)
    {
        Vec3 x = world->position[i];
        Vec3 v = world->velocity[i];

        float reach = thickness + 2.0f * vec3_length(v) * dt +
                      vec3_length(world->gravity) * dt * dt;

        float gaps[6] = {
            x.y - lo.y, hi.y - x.y, x.x - lo.x, hi.x - x.x, x.z - lo.z, hi.z - x.z
        };

        static const Vec3 NORMALS[6] = {
            {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f},
            {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f}
        };

        for (int p = 0; p < 6; ++p)
        {
            if (gaps[p] > reach)
                continue;

            PhysicsContact contact = {
                .kind = PHYSICS_CONTACT_PLANE,
                .node = i,
                .plane = p,
                .normal = NORMALS[p],
                .approachSpeed = fmaxf(-vec3_dot(v, NORMALS[p]), 0.0f)
            };

            set_pair(&contact, world->bodies[world->nodeBody[i]].material,
                     world->boundaryMaterial);

            add_contact(world, &contact);
        }
    }
}

/* ---------------------------------------------------------------- */
/* Surfaces                                                           */
/* ---------------------------------------------------------------- */

static int cell_coordinate(float value, float origin, int count)
{
    int c = (int)floorf((value - origin) / CELL_SIZE);

    return c < 0 ? 0 : c >= count ? count - 1 : c;
}

static bool build_hash(PhysicsWorld *world, float margin)
{
    Vec3 lo = world->boundsMin;
    Vec3 hi = world->boundsMax;

    hash.cellsX = (int)ceilf((hi.x - lo.x) / CELL_SIZE) + 1;
    hash.cellsY = (int)ceilf((hi.y - lo.y) / CELL_SIZE) + 1;
    hash.cellsZ = (int)ceilf((hi.z - lo.z) / CELL_SIZE) + 1;

    int cells = hash.cellsX * hash.cellsY * hash.cellsZ;

    if (cells > hash.headCapacity)
    {
        int *heads = realloc(hash.heads, sizeof(int) * (size_t)cells);

        if (heads == NULL)
            return false;

        hash.heads = heads;
        hash.headCapacity = cells;
    }

    memset(hash.heads, 0xFF, sizeof(int) * (size_t)cells);

    hash.entryCount = 0;

    for (int f = 0; f < world->triangleCount; ++f)
    {
        const int *t = world->triangles[f];

        Vec3 a = world->position[t[0]];
        Vec3 b = world->position[t[1]];
        Vec3 c = world->position[t[2]];

        Vec3 mn = vec3(fminf(a.x, fminf(b.x, c.x)) - margin,
                       fminf(a.y, fminf(b.y, c.y)) - margin,
                       fminf(a.z, fminf(b.z, c.z)) - margin);
        Vec3 mx = vec3(fmaxf(a.x, fmaxf(b.x, c.x)) + margin,
                       fmaxf(a.y, fmaxf(b.y, c.y)) + margin,
                       fmaxf(a.z, fmaxf(b.z, c.z)) + margin);

        int x0 = cell_coordinate(mn.x, lo.x, hash.cellsX), x1 = cell_coordinate(mx.x, lo.x, hash.cellsX);
        int y0 = cell_coordinate(mn.y, lo.y, hash.cellsY), y1 = cell_coordinate(mx.y, lo.y, hash.cellsY);
        int z0 = cell_coordinate(mn.z, lo.z, hash.cellsZ), z1 = cell_coordinate(mx.z, lo.z, hash.cellsZ);

        for (int z = z0; z <= z1; ++z)
        {
            for (int y = y0; y <= y1; ++y)
            {
                for (int x = x0; x <= x1; ++x)
                {
                    if (hash.entryCount >= hash.entryCapacity)
                    {
                        int capacity = hash.entryCapacity > 0 ? 2 * hash.entryCapacity : 4096;

                        int *next = realloc(hash.next, sizeof(int) * (size_t)capacity);
                        if (next == NULL) return false;
                        hash.next = next;

                        int *triangle = realloc(hash.triangle, sizeof(int) * (size_t)capacity);
                        if (triangle == NULL) return false;
                        hash.triangle = triangle;

                        hash.entryCapacity = capacity;
                    }

                    int cell = (z * hash.cellsY + y) * hash.cellsX + x;
                    int entry = hash.entryCount++;

                    hash.triangle[entry] = f;
                    hash.next[entry] = hash.heads[cell];
                    hash.heads[cell] = entry;
                }
            }
        }
    }

    return true;
}

/* Closest point of triangle abc to p, as barycentric weights (Ericson). */
static void closest_on_triangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c, float bary[3])
{
    Vec3 ab = vec3_sub(b, a), ac = vec3_sub(c, a), ap = vec3_sub(p, a);
    float d1 = vec3_dot(ab, ap), d2 = vec3_dot(ac, ap);

    if (d1 <= 0.0f && d2 <= 0.0f) { bary[0] = 1; bary[1] = 0; bary[2] = 0; return; }

    Vec3 bp = vec3_sub(p, b);
    float d3 = vec3_dot(ab, bp), d4 = vec3_dot(ac, bp);

    if (d3 >= 0.0f && d4 <= d3) { bary[0] = 0; bary[1] = 1; bary[2] = 0; return; }

    float vc = d1 * d4 - d3 * d2;

    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
    {
        float v = d1 / (d1 - d3);
        bary[0] = 1 - v; bary[1] = v; bary[2] = 0;
        return;
    }

    Vec3 cp = vec3_sub(p, c);
    float d5 = vec3_dot(ab, cp), d6 = vec3_dot(ac, cp);

    if (d6 >= 0.0f && d5 <= d6) { bary[0] = 0; bary[1] = 0; bary[2] = 1; return; }

    float vb = d5 * d2 - d1 * d6;

    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
    {
        float w = d2 / (d2 - d6);
        bary[0] = 1 - w; bary[1] = 0; bary[2] = w;
        return;
    }

    float va = d3 * d6 - d5 * d4;

    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
    {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        bary[0] = 0; bary[1] = 1 - w; bary[2] = w;
        return;
    }

    float denominator = 1.0f / (va + vb + vc);
    float v = vb * denominator;
    float w = vc * denominator;

    bary[0] = 1 - v - w; bary[1] = v; bary[2] = w;
}

static void detect_surfaces(PhysicsWorld *world, float dt)
{
    if (world->bodyCount < 2)
        return;

    float thickness = world->settings.contactThickness;

    /* Largest node speed bounds how far anything moves this step. */
    float fastest = 0.0f;

    for (int i = 0; i < world->nodeCount; ++i)
        fastest = fmaxf(fastest, vec3_length(world->velocity[i]));

    float margin = thickness + 2.0f * fastest * dt;

    if (!build_hash(world, margin))
        return;

    Vec3 lo = world->boundsMin;

    for (int i = 0; i < world->nodeCount; ++i)
    {
        if (!world->surfaceNode[i])
            continue;

        int body = world->nodeBody[i];
        Vec3 p = world->position[i];

        float reach = thickness + 2.0f * vec3_length(world->velocity[i]) * dt + margin;

        int cx = cell_coordinate(p.x, lo.x, hash.cellsX);
        int cy = cell_coordinate(p.y, lo.y, hash.cellsY);
        int cz = cell_coordinate(p.z, lo.z, hash.cellsZ);

        int cell = (cz * hash.cellsY + cy) * hash.cellsX + cx;

        float bestDistance = reach;
        PhysicsContact best = {0};
        bool found = false;

        for (int entry = hash.heads[cell]; entry >= 0; entry = hash.next[entry])
        {
            int f = hash.triangle[entry];

            if (world->triangleBody[f] == body)
                continue;

            const int *t = world->triangles[f];

            Vec3 a = world->position[t[0]];
            Vec3 b = world->position[t[1]];
            Vec3 c = world->position[t[2]];

            Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));

            float bary[3];

            closest_on_triangle(p, a, b, c, bary);

            Vec3 q = vec3_add(vec3_add(vec3_scale(a, bary[0]), vec3_scale(b, bary[1])),
                              vec3_scale(c, bary[2]));

            Vec3 d = vec3_sub(p, q);
            float signedDistance = vec3_dot(d, normal);

            /* In front of the surface, or slightly inside it. */
            if (signedDistance < -MAX_PENETRATION)
                continue;

            float distance = vec3_length(d);

            if (distance >= bestDistance)
                continue;

            bestDistance = distance;
            found = true;

            Vec3 relative = vec3_sub(world->velocity[i],
                vec3_add(vec3_add(vec3_scale(world->velocity[t[0]], bary[0]),
                                  vec3_scale(world->velocity[t[1]], bary[1])),
                         vec3_scale(world->velocity[t[2]], bary[2])));

            best = (PhysicsContact){
                .kind = PHYSICS_CONTACT_TRIANGLE,
                .node = i,
                .triangle = f,
                .bary = {bary[0], bary[1], bary[2]},
                .normal = normal,
                .approachSpeed = fmaxf(-vec3_dot(relative, normal), 0.0f)
            };

            set_pair(&best, world->bodies[body].material,
                     world->bodies[world->triangleBody[f]].material);
        }

        if (found)
            add_contact(world, &best);
    }
}

void physics_collision_detect(PhysicsWorld *world, float dt)
{
    if (!pairTableReady)
        build_pair_table();

    world->contactCount = 0;

    detect_planes(world, dt);
    detect_surfaces(world, dt);
}
