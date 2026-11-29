#include "physics/collision.h"

#include <stdlib.h>
#include <string.h>

#include "physics/contact_model.h"

/* Spatial hash cell size, m. */
#define CELL_SIZE 0.25f

/* Bound used only to initialise the nearest-candidate search, m/s. */
#define CONTACT_MAX_TRIANGLE_SPEED 50.0f

/* Nodes deeper than this behind a surface are not pushed through it. */
#define MAX_PENETRATION 0.15f

/*
 * Hashed uniform grid of surface triangles. The cell size follows the
 * triangles (twice their mean edge, or the motion margin if larger), so
 * small, close objects do not put thousands of triangles in one cell;
 * cells map to buckets by a hash (no dense grid over the room).
 */
typedef struct
{
    float cellSize;
    unsigned int mask;      /* buckets - 1 (power of two)       */
    int *heads;             /* first entry per bucket, -1 = empty */
    int headCapacity;

    int *next;              /* entry linked list */
    int *triangle;          /* entry -> triangle */
    int entryCount;
    int entryCapacity;

} SpatialHash;

static SpatialHash hash;

/* Per-triangle stamp: a triangle found through several cells is tested once per node. */
static unsigned int *visited;
static int visitedCapacity;
static unsigned int stamp;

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
        /* A rigid body's interior nodes never reach a wall before its surface. */
        if (!world->surfaceNode[i] && world->bodies[world->nodeBody[i]].dynamics == PHYSICS_DYNAMICS_RIGID)
            continue;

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

            set_pair(&contact, (PhysicsMaterialId)world->nodeMaterial[i],
                     world->boundaryMaterial);

            add_contact(world, &contact);
        }
    }
}

/* ---------------------------------------------------------------- */
/* Surfaces                                                           */
/* ---------------------------------------------------------------- */

static int cell_coordinate(float value, float origin)
{
    return (int)floorf((value - origin) / hash.cellSize);
}

static int bucket(int x, int y, int z)
{
    unsigned int h = (unsigned int)x * 73856093u ^ (unsigned int)y * 19349663u ^ (unsigned int)z * 83492791u;

    return (int)(h & hash.mask);
}

static float triangle_margin(const PhysicsWorld *world, int f, float dt)
{
    const int *t = world->triangles[f];
    float speed = fmaxf(vec3_length(world->velocity[t[0]]),
                        fmaxf(vec3_length(world->velocity[t[1]]), vec3_length(world->velocity[t[2]])));

    return 2.0f * speed * dt;
}

static bool build_hash(PhysicsWorld *world, float dt)
{
    Vec3 lo = world->boundsMin;

    double edges = 0.0;

    for (int f = 0; f < world->triangleCount; ++f)
    {
        const int *t = world->triangles[f];
        edges += vec3_length(vec3_sub(world->position[t[1]], world->position[t[0]]));
    }

    float meanEdge = world->triangleCount > 0 ? (float)(edges / world->triangleCount) : CELL_SIZE;

    hash.cellSize = fminf(fmaxf(2.0f * meanEdge, 0.02f), CELL_SIZE);

    int cells = 4096;

    while (cells < 4 * world->triangleCount)
        cells *= 2;

    hash.mask = (unsigned int)(cells - 1);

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

        /*
         * Triangles are hashed where they are; motion is covered at query
         * time (the node widens its search by the other body's speed).
         * Inflating fast triangles put each into ~1000 small cells.
         */
        float margin = 0.0f;

        Vec3 mn = vec3(fminf(a.x, fminf(b.x, c.x)) - margin,
                       fminf(a.y, fminf(b.y, c.y)) - margin,
                       fminf(a.z, fminf(b.z, c.z)) - margin);
        Vec3 mx = vec3(fmaxf(a.x, fmaxf(b.x, c.x)) + margin,
                       fmaxf(a.y, fmaxf(b.y, c.y)) + margin,
                       fmaxf(a.z, fmaxf(b.z, c.z)) + margin);

        /* A non-finite or absurdly large box (a diverging body) is not hashed. */
        if (!(isfinite(mn.x) && isfinite(mn.y) && isfinite(mn.z) && isfinite(mx.x) && isfinite(mx.y) && isfinite(mx.z)) ||
            vec3_length(vec3_sub(mx, mn)) > 64.0f * hash.cellSize)
            continue;

        int x0 = cell_coordinate(mn.x, lo.x), x1 = cell_coordinate(mx.x, lo.x);
        int y0 = cell_coordinate(mn.y, lo.y), y1 = cell_coordinate(mx.y, lo.y);
        int z0 = cell_coordinate(mn.z, lo.z), z1 = cell_coordinate(mx.z, lo.z);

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

                    int cell = bucket(x, y, z);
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

    /*
     * Reach per pair: the node's own motion plus the triangle's own
     * motion this step (not the fastest node in the world: while one
     * object falls at 3 m/s, every resting node used to search 10 cm
     * around itself, giving thousands of far contacts and 40 ms steps).
     */
    if (!build_hash(world, dt))
        return;

    float gravityReach = vec3_length(world->gravity) * dt * dt;

    if (world->triangleCount > visitedCapacity)
    {
        unsigned int *grown = realloc(visited, sizeof(unsigned int) * (size_t)world->triangleCount);

        if (grown == NULL)
            return;

        visited = grown;
        visitedCapacity = world->triangleCount;
        memset(visited, 0, sizeof(unsigned int) * (size_t)visitedCapacity);
        stamp = 0;
    }

    /* Each body's box, inflated by its surface's motion this step. */
    Vec3 boxMin[PHYSICS_MAX_BODIES], boxMax[PHYSICS_MAX_BODIES];
    float bodyMotion[PHYSICS_MAX_BODIES];

    for (int b = 0; b < world->bodyCount; ++b)
    {
        const PhysicsBody *body = &world->bodies[b];
        Vec3 mn = vec3(1e30f, 1e30f, 1e30f), mx = vec3(-1e30f, -1e30f, -1e30f);
        float fastest = 0.0f;

        for (int i = body->firstNode; i < body->firstNode + body->nodeCount; ++i)
        {
            Vec3 x = world->position[i];

            mn = vec3(fminf(mn.x, x.x), fminf(mn.y, x.y), fminf(mn.z, x.z));
            mx = vec3(fmaxf(mx.x, x.x), fmaxf(mx.y, x.y), fmaxf(mx.z, x.z));
            fastest = fmaxf(fastest, vec3_length(world->velocity[i]));
        }

        bodyMotion[b] = 2.0f * fastest * dt;

        boxMin[b] = vec3(mn.x - bodyMotion[b], mn.y - bodyMotion[b], mn.z - bodyMotion[b]);
        boxMax[b] = vec3(mx.x + bodyMotion[b], mx.y + bodyMotion[b], mx.z + bodyMotion[b]);
    }

    Vec3 lo = world->boundsMin;

    for (int i = 0; i < world->nodeCount; ++i)
    {
        if (!world->surfaceNode[i])
            continue;

        int body = world->nodeBody[i];
        Vec3 p = world->position[i];

        float nodeReach = thickness + 2.0f * vec3_length(world->velocity[i]) * dt + gravityReach;
        float reach = nodeReach + 2.0f * CONTACT_MAX_TRIANGLE_SPEED * dt;   /* upper bound for "best" */

        if (!(isfinite(p.x) && isfinite(p.y) && isfinite(p.z) && isfinite(nodeReach)))
            continue;

        if (++stamp == 0)
        {
            memset(visited, 0, sizeof(unsigned int) * (size_t)visitedCapacity);
            stamp = 1;
        }

        /*
         * Prefer the nearest surface the node is in front of; only if
         * there is none, the nearest one it has penetrated. Through thin
         * walls (3 mm sheets, 6 mm flanges) the far face is often closer
         * than MAX_PENETRATION, and matching it would push the node
         * through.
         */
        float bestDistance = reach;
        float bestBehind = reach;
        PhysicsContact best = {0};
        PhysicsContact behind = {0};
        bool found = false;
        bool foundBehind = false;

        /*
         * Search only where another body is: the part of the node's
         * reach box inside that body's box (a fast node in empty air
         * costs nothing).
         */
        for (int other = 0; other < world->bodyCount; ++other)
        {
        if (other == body)
            continue;

        float search = nodeReach + bodyMotion[other];

        Vec3 qmin = vec3(fmaxf(p.x - search, boxMin[other].x), fmaxf(p.y - search, boxMin[other].y),
                         fmaxf(p.z - search, boxMin[other].z));
        Vec3 qmax = vec3(fminf(p.x + search, boxMax[other].x), fminf(p.y + search, boxMax[other].y),
                         fminf(p.z + search, boxMax[other].z));

        if (qmin.x > qmax.x || qmin.y > qmax.y || qmin.z > qmax.z)
            continue;

        int x0 = cell_coordinate(qmin.x, lo.x), x1 = cell_coordinate(qmax.x, lo.x);
        int y0 = cell_coordinate(qmin.y, lo.y), y1 = cell_coordinate(qmax.y, lo.y);
        int z0 = cell_coordinate(qmin.z, lo.z), z1 = cell_coordinate(qmax.z, lo.z);

        for (int cz = z0; cz <= z1; ++cz)
        for (int cy = y0; cy <= y1; ++cy)
        for (int cx = x0; cx <= x1; ++cx)
        for (int entry = hash.heads[bucket(cx, cy, cz)]; entry >= 0; entry = hash.next[entry])
        {
            int f = hash.triangle[entry];

            if (world->triangleBody[f] != other || visited[f] == stamp)
                continue;

            visited[f] = stamp;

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

            /*
             * Closest point on an edge or a vertex of the triangle, node
             * outside: the contact normal is the direction from that
             * point to the node, not the face normal (a node resting on
             * a top face near its edge would otherwise be pushed
             * sideways by the neighbouring side face).
             */
            bool onBoundary = bary[0] < 1.0e-5f || bary[1] < 1.0e-5f || bary[2] < 1.0e-5f;
            float separation = vec3_length(d);

            if (onBoundary && signedDistance > 0.0f && separation > 1.0e-6f)
                normal = vec3_scale(d, 1.0f / separation);

            /* In front of the surface, or slightly inside it. */
            if (signedDistance < -MAX_PENETRATION)
                continue;

            float distance = vec3_length(d);
            bool inFront = signedDistance >= -world->settings.contactThickness;

            /* In front or penetrated, a candidate must be within this pair's reach. */
            if (distance > nodeReach + triangle_margin(world, f, dt))
                continue;

            if (distance >= (inFront ? bestDistance : bestBehind))
                continue;

            PhysicsContact *slot = inFront ? &best : &behind;

            if (inFront)
            {
                bestDistance = distance;
                found = true;
            }
            else
            {
                bestBehind = distance;
                foundBehind = true;
            }

            Vec3 relative = vec3_sub(world->velocity[i],
                vec3_add(vec3_add(vec3_scale(world->velocity[t[0]], bary[0]),
                                  vec3_scale(world->velocity[t[1]], bary[1])),
                         vec3_scale(world->velocity[t[2]], bary[2])));

            *slot = (PhysicsContact){
                .kind = PHYSICS_CONTACT_TRIANGLE,
                .node = i,
                .triangle = f,
                .bary = {bary[0], bary[1], bary[2]},
                .normal = normal,
                .approachSpeed = fmaxf(-vec3_dot(relative, normal), 0.0f)
            };

            set_pair(slot, (PhysicsMaterialId)world->nodeMaterial[i],
                     (PhysicsMaterialId)world->triangleMaterial[f]);
        }

        }   /* other bodies */

        if (found)
            add_contact(world, &best);
        else if (foundBehind)
            add_contact(world, &behind);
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
