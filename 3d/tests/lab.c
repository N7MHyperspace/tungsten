#include "lab.h"

#include <math.h>
#include <stdlib.h>

#define LAB_STEP (1.0f / 60.0f)

static double labTime;

float lab_random(unsigned int *seed, float lo, float hi)
{
    *seed = *seed * 1664525u + 1013904223u;
    return lo + (hi - lo) * (float)(*seed >> 8) / 16777216.0f;
}

void lab_room(PhysicsWorld *world)
{
    physics_world_init(world, vec3(WORKSHOP_MIN_X, 0, WORKSHOP_MIN_Z), vec3(WORKSHOP_MAX_X, WORKSHOP_HEIGHT, WORKSHOP_MAX_Z));
    labTime = 0.0;
}

int lab_spawn(PhysicsWorld *world, WorkshopObject object, Vec3 position, Quat orientation)
{
    return workshop_add_object(world, object, position, orientation);
}

/* Convex hull (monotone chain) of 2D points, in place; returns the count. */
static int hull(float (*p)[2], int n)
{
    /* Insertion sort by x then z. */
    for (int i = 1; i < n; ++i)
    {
        float a = p[i][0], b = p[i][1];
        int j = i - 1;

        while (j >= 0 && (p[j][0] > a || (p[j][0] == a && p[j][1] > b)))
        {
            p[j + 1][0] = p[j][0];
            p[j + 1][1] = p[j][1];
            --j;
        }

        p[j + 1][0] = a;
        p[j + 1][1] = b;
    }

    if (n < 3)
        return n;

    float (*h)[2] = malloc(sizeof(float[2]) * (size_t)(2 * n));
    int k = 0;

#define CROSS(o, a, b) (((a)[0] - (o)[0]) * ((b)[1] - (o)[1]) - ((a)[1] - (o)[1]) * ((b)[0] - (o)[0]))

    for (int i = 0; i < n; ++i)
    {
        while (k >= 2 && CROSS(h[k - 2], h[k - 1], p[i]) <= 0.0f)
            --k;

        h[k][0] = p[i][0];
        h[k][1] = p[i][1];
        ++k;
    }

    for (int i = n - 2, t = k + 1; i >= 0; --i)
    {
        while (k >= t && CROSS(h[k - 2], h[k - 1], p[i]) <= 0.0f)
            --k;

        h[k][0] = p[i][0];
        h[k][1] = p[i][1];
        ++k;
    }

#undef CROSS

    int count = k - 1;

    for (int i = 0; i < count; ++i)
    {
        p[i][0] = h[i][0];
        p[i][1] = h[i][1];
    }

    free(h);

    return count;
}

/* Signed distance from q to the edges of a counter-clockwise convex polygon (> 0 inside). */
static float inside_margin(float (*poly)[2], int n, float qx, float qz)
{
    if (n < 3)
        return -1.0f;

    float margin = 1e30f;

    for (int i = 0; i < n; ++i)
    {
        const float *a = poly[i];
        const float *b = poly[(i + 1) % n];
        float ex = b[0] - a[0], ez = b[1] - a[1];
        float length = sqrtf(ex * ex + ez * ez);

        if (length < 1e-9f)
            continue;

        /* Left of the edge is inside for counter-clockwise order. */
        float d = (ex * (qz - a[1]) - ez * (qx - a[0])) / length;

        margin = fminf(margin, d);
    }

    return margin;
}

LabState lab_state(const PhysicsWorld *world, int body)
{
    const PhysicsBody *b = &world->bodies[body];
    LabState s = {0};

    s.time = labTime;

    double c[3] = {0, 0, 0}, v[3] = {0, 0, 0};

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        double m = world->mass[i];

        c[0] += m * world->position[i].x; c[1] += m * world->position[i].y; c[2] += m * world->position[i].z;
        v[0] += m * world->velocity[i].x; v[1] += m * world->velocity[i].y; v[2] += m * world->velocity[i].z;
    }

    s.centre = vec3((float)(c[0] / b->mass), (float)(c[1] / b->mass), (float)(c[2] / b->mass));
    s.velocity = vec3((float)(v[0] / b->mass), (float)(v[1] / b->mass), (float)(v[2] / b->mass));
    s.lowest = 1e30f;

    double l[3] = {0, 0, 0};

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 r = vec3_sub(world->position[i], s.centre);
        Vec3 u = world->velocity[i];
        double m = world->mass[i];

        l[0] += m * ((double)r.y * u.z - (double)r.z * u.y);
        l[1] += m * ((double)r.z * u.x - (double)r.x * u.z);
        l[2] += m * ((double)r.x * u.y - (double)r.y * u.x);
        s.kinetic += 0.5 * m * vec3_dot(u, u);
        s.potential += m * 9.81 * world->position[i].y;
        s.lowest = fminf(s.lowest, world->position[i].y);
    }

    s.angularMomentum = vec3((float)l[0], (float)l[1], (float)l[2]);

    if (b->dynamics == PHYSICS_DYNAMICS_RIGID)
    {
        s.orientation = world->rigid[body].orientation;
        s.angularVelocity = world->rigid[body].angularVelocity;
    }
    else
    {
        s.orientation = quat_identity();
    }

    /* Floor contacts and the support polygon. */
    float (*points)[2] = malloc(sizeof(float[2]) * (size_t)(world->contactCount + 1));
    int n = 0;

    for (int i = 0; i < world->contactCount; ++i)
    {
        const PhysicsContact *k = &world->contacts[i];

        if (k->kind != PHYSICS_CONTACT_PLANE || world->nodeBody[k->node] != body || k->normal.y < 0.9f)
            continue;

        if (k->active && k->normalForce > 0.0f)
        {
            s.floorContacts++;
            s.floorForce += k->normalForce;
        }

        /*
         * Support polygon: every node lying on the floor (within 1 mm of
         * the contact margin), active or not (rigid bodies solve only a
         * 4-point manifold, but the whole face supports them).
         */
        if (world->position[k->node].y <= world->settings.contactThickness + 0.001f)
        {
            points[n][0] = world->position[k->node].x;
            points[n][1] = world->position[k->node].z;
            ++n;
        }
    }

    int corners = hull(points, n);

    s.supportMargin = inside_margin(points, corners, s.centre.x, s.centre.z);
    free(points);

    return s;
}

void lab_print(FILE *out, const char *label, const LabState *s)
{
    fprintf(out,
            "  [%6.2f s] %-10s centre (%.3f, %.3f, %.3f) m  q (%.3f %.3f %.3f %.3f)  v %.3f m/s  w %.3f rad/s  "
            "lowest %.4f m  floor contacts %d (%.1f N)  support margin %+.1f mm\n",
            s->time, label, s->centre.x, s->centre.y, s->centre.z, s->orientation.x, s->orientation.y,
            s->orientation.z, s->orientation.w, vec3_length(s->velocity), vec3_length(s->angularVelocity),
            s->lowest, s->floorContacts, s->floorForce, 1000.0f * s->supportMargin);
}

void lab_step(PhysicsWorld *world, int body, LabStepCallback callback, void *user)
{
    static int counter;

    physics_world_step(world, LAB_STEP);
    labTime += LAB_STEP;

    if (callback != NULL)
        callback(world, body, counter, user);

    counter++;
}

bool lab_settle(PhysicsWorld *world, int body, float maxSeconds, float *seconds, LabStepCallback callback, void *user)
{
    int calm = 0;
    int steps = (int)(maxSeconds / LAB_STEP);

    for (int step = 0; step < steps; ++step)
    {
        lab_step(world, body, callback, user);

        LabState s = lab_state(world, body);
        bool still = vec3_length(s.velocity) < 0.005f && vec3_length(s.angularVelocity) < 0.05f;

        calm = still ? calm + 1 : 0;

        if (calm >= 30)
        {
            if (seconds != NULL)
                *seconds = (float)(step + 1) * LAB_STEP;

            return true;
        }
    }

    if (seconds != NULL)
        *seconds = maxSeconds;

    return false;
}

void lab_impulse(PhysicsWorld *world, int body, Vec3 point, Vec3 impulse)
{
    const PhysicsBody *b = &world->bodies[body];
    LabState s = lab_state(world, body);

    /* Inertia about the centre, world frame, from the nodes. */
    Mat3 inertia = mat3_zero();

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
    {
        Vec3 r = vec3_sub(world->position[i], s.centre);
        Mat3 term = mat3_add(mat3_scale(mat3_identity(), vec3_dot(r, r)), mat3_scale(mat3_outer(r, r), -1.0f));

        inertia = mat3_add(inertia, mat3_scale(term, world->mass[i]));
    }

    Vec3 dv = vec3_scale(impulse, 1.0f / b->mass);
    Vec3 dw = mat3_mul_vec(mat3_inverse(inertia), vec3_cross(vec3_sub(point, s.centre), impulse));

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        world->velocity[i] = vec3_add(world->velocity[i], vec3_add(dv, vec3_cross(dw, vec3_sub(world->position[i], s.centre))));
}

void lab_throw(PhysicsWorld *world, int body, Vec3 velocity, Vec3 spin)
{
    const PhysicsBody *b = &world->bodies[body];
    LabState s = lab_state(world, body);

    for (int i = b->firstNode; i < b->firstNode + b->nodeCount; ++i)
        world->velocity[i] = vec3_add(velocity, vec3_cross(spin, vec3_sub(world->position[i], s.centre)));
}

Vec3 lab_upper_surface_point(const PhysicsWorld *world, int body, unsigned int *seed)
{
    const PhysicsBody *b = &world->bodies[body];
    LabState s = lab_state(world, body);

    for (int attempt = 0; attempt < 1000; ++attempt)
    {
        int f = b->firstTriangle + (int)lab_random(seed, 0.0f, (float)b->triangleCount - 0.01f);
        Vec3 p = world->position[world->triangles[f][0]];

        if (p.y >= s.centre.y)
            return p;
    }

    return s.centre;
}
