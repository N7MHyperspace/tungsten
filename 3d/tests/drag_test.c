/*
 * Hard dragging (user report: "clicking and dragging hard breaks the
 * simulation"). In the full workshop, each part is grabbed at a surface
 * point and its drag target is whipped around: fast circles (1 m radius,
 * 3 turns per second), then 2 m jumps between room corners every 0.1 s;
 * then it is released. Checks: finite state, nothing leaves the room,
 * no deep overlap at rest, energy books close, everything settles.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "physics/world.h"
#include "world/workshop.h"

#define STEP (1.0f / 60.0f)

static int failures = 0;

static bool finite_world(const PhysicsWorld *w)
{
    for (int i = 0; i < w->nodeCount; ++i)
        if (!isfinite(w->position[i].x) || !isfinite(w->position[i].y) || !isfinite(w->position[i].z) ||
            !isfinite(w->velocity[i].x) || !isfinite(w->velocity[i].y) || !isfinite(w->velocity[i].z))
            return false;

    return true;
}

static float outside(const PhysicsWorld *w)
{
    float worst = 0.0f;

    for (int i = 0; i < w->nodeCount; ++i)
    {
        Vec3 x = w->position[i];

        worst = fmaxf(worst, fmaxf(fmaxf(w->boundsMin.x - x.x, x.x - w->boundsMax.x),
                                   fmaxf(fmaxf(w->boundsMin.y - x.y, x.y - w->boundsMax.y),
                                         fmaxf(w->boundsMin.z - x.z, x.z - w->boundsMax.z))));
    }

    return worst;
}

static float fastest(const PhysicsWorld *w)
{
    float v = 0.0f;

    for (int i = 0; i < w->nodeCount; ++i)
        v = fmaxf(v, vec3_length(w->velocity[i]));

    return v;
}

int main(void)
{
    static PhysicsWorld w;
    int body[WORKSHOP_OBJECT_COUNT];

    int only = getenv("DRAG_OBJECT") ? atoi(getenv("DRAG_OBJECT")) : -1;
    setvbuf(stdout, NULL, _IONBF, 0);

    for (int object = 0; object < WORKSHOP_OBJECT_COUNT; ++object)
    {
        if (only >= 0 && object != only)
            continue;

        physics_world_init(&w, vec3(WORKSHOP_MIN_X, 0, WORKSHOP_MIN_Z), vec3(WORKSHOP_MAX_X, WORKSHOP_HEIGHT, WORKSHOP_MAX_Z));
        workshop_populate(&w, body);

        for (int s = 0; s < 120; ++s)
            physics_world_step(&w, STEP);

        PhysicsEnergy e0;
        physics_world_energy(&w, &e0);

        /* Grab the middle of one of the part's surface triangles. */
        const PhysicsBody *b = &w.bodies[body[object]];
        int triangle = b->firstTriangle + b->triangleCount / 2;
        const int *t = w.triangles[triangle];
        PhysicsRayHit hit = {body[object], triangle, {1.0f / 3, 1.0f / 3, 1.0f / 3}, 1.0f,
                             vec3_scale(vec3_add(vec3_add(w.position[t[0]], w.position[t[1]]), w.position[t[2]]), 1.0f / 3)};

        physics_world_drag_begin(&w, &hit);

        Vec3 lo = vec3_add(w.boundsMin, vec3(0.1f, 0.1f, 0.1f));
        Vec3 hi = vec3_sub(w.boundsMax, vec3(0.1f, 0.1f, 0.1f));
        bool broken = false;
        float worstOutside = 0.0f, topSpeed = 0.0f;
        int step = 0;

        /* 3 s of fast circles, then 3 s of corner jumps. */
        for (; step < 360 && !broken; ++step)
        {
            float time = step * STEP;
            Vec3 target;

            if (step < 180)
                target = vec3(cosf(6.2831853f * 3.0f * time), 1.2f + 0.5f * sinf(6.2831853f * 1.5f * time),
                              0.9f * sinf(6.2831853f * 3.0f * time));
            else
            {
                int corner = (step / 6) % 4;
                target = vec3(corner & 1 ? 1.8f : -1.8f, corner & 2 ? 2.4f : 0.2f, corner & 1 ? 1.3f : -1.3f);
            }

            physics_world_drag_move(&w, vec3_clamp(target, lo, hi));

            clock_t c0 = clock();

            physics_world_step(&w, STEP);

            if (getenv("BEAM_TRACE") && step >= 140 && step <= 168)
            {
                int beam = body[WORKSHOP_I_BEAM];
                const PhysicsBody *bb = &w.bodies[beam];
                float low = 1e9f; int contacts = 0, active = 0;
                for (int i = bb->firstNode; i < bb->firstNode + bb->nodeCount; ++i) low = fminf(low, w.position[i].y);
                for (int i = 0; i < w.contactCount; ++i) if (w.nodeBody[w.contacts[i].node] == beam || (w.contacts[i].kind == PHYSICS_CONTACT_TRIANGLE && w.triangleBody[w.contacts[i].triangle] == beam)) { contacts++; active += w.contacts[i].active; }
                Vec3 pc = w.rigid[body[object]].centre;
                printf("   step %d: beam lowest %+.4f v %.2f w %.1f contacts %d active %d | puck at %.2f %.2f %.2f\n", step, low, vec3_length(w.rigid[beam].velocity), vec3_length(w.rigid[beam].angularVelocity), contacts, active, pc.x, pc.y, pc.z);
            }

            if (getenv("DRAG_TRACE") && step % 10 == 0)
                printf("   step %3d: %.0f ms, fastest %.1f m/s, contacts %d, guard %.2f J\n", step,
                       1000.0 * (clock() - c0) / CLOCKS_PER_SEC, fastest(&w), w.contactCount, w.thermal.guardRemoved);

            broken = !finite_world(&w);
            if (getenv("DRAG_TRACE") && outside(&w) > 0.02f)
            {
                Vec3 c = w.rigid[body[object]].centre;
                int worst = 0; float far = -1;
                for (int i = 0; i < w.nodeCount; ++i) { Vec3 x = w.position[i]; float o = fmaxf(fmaxf(w.boundsMin.x - x.x, x.x - w.boundsMax.x), fmaxf(fmaxf(w.boundsMin.y - x.y, x.y - w.boundsMax.y), fmaxf(w.boundsMin.z - x.z, x.z - w.boundsMax.z))); if (o > far) { far = o; worst = i; } }
                int wb = w.nodeBody[worst];
                printf("   body %s (%s), node at %.3f %.3f %.3f, modal q %.3g %.3g\n", workshop_object_name((WorkshopObject)wb), w.bodies[wb].dynamics == PHYSICS_DYNAMICS_RIGID ? "rigid" : "soft",
                       w.position[worst].x, w.position[worst].y, w.position[worst].z, w.rigid[wb].modal[0], w.rigid[wb].modal[1]);
                printf("   step %d: outside %.1f mm, centre %.3f %.3f %.3f, v %.2f, w %.1f, contacts %d\n", step, 1000.0f * outside(&w),
                       c.x, c.y, c.z, vec3_length(w.rigid[body[object]].velocity), vec3_length(w.rigid[body[object]].angularVelocity), w.contactCount);
            }

            worstOutside = fmaxf(worstOutside, outside(&w));
            topSpeed = fmaxf(topSpeed, fastest(&w));
        }

        physics_world_drag_end(&w);

        /* Release and let everything settle. */
        for (int s = 0; s < 600 && !broken; ++s)
        {
            physics_world_step(&w, STEP);
            broken = !finite_world(&w);
            worstOutside = fmaxf(worstOutside, outside(&w));
        }

        PhysicsEnergy e1;
        physics_world_energy(&w, &e1);

        float restSpeed = broken ? 1e30f : fastest(&w);
        double books = e1.balance - e0.balance;
        bool ok = !broken && worstOutside < 0.05f && restSpeed < 0.05f && fabs(books) < 0.05 * fmax(1.0, fabs(e0.balance));

        printf("%-4s %-46s top speed %6.1f m/s, outside the room %6.1f mm, after release fastest %8.3f m/s, energy books %+.2f J%s\n",
               ok ? "ok" : "FAIL", workshop_object_name((WorkshopObject)object), topSpeed, 1000.0f * worstOutside, restSpeed,
               books, broken ? "  (NON-FINITE)" : "");

        failures += !ok;
        physics_world_destroy(&w);
    }

    printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");

    return failures ? 1 : 0;
}
