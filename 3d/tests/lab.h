#ifndef TUNGSTEN_LAB_H
#define TUNGSTEN_LAB_H

#include <stdbool.h>
#include <stdio.h>

#include "physics/world.h"
#include "world/workshop.h"

/*
 * The lab: experiments on one part at a time, in the workshop room.
 *
 *     PhysicsWorld w;
 *     lab_room(&w);
 *     int b = lab_spawn(&w, WORKSHOP_OAK_PLANK, vec3(0, 0.3f, 0), quat_identity());
 *     lab_settle(&w, b, 10.0f, NULL, NULL);          wait until it rests
 *     lab_print(stdout, "settled", lab_state(&w, b));
 *     lab_impulse(&w, b, point, vec3(0, 2, 0));      hit it (N s)
 *     lab_throw(&w, b, velocity, spin);              or throw it
 *
 * A callback sees every step (to record audio, trajectories...).
 */

typedef struct
{
    double time;                /* s since the lab started                         */
    Vec3 centre;                /* centre of mass, m                               */
    Quat orientation;
    Vec3 velocity;              /* m/s                                             */
    Vec3 angularVelocity;       /* rad/s, world                                    */
    Vec3 angularMomentum;       /* about the centre, kg m^2/s                      */

    double kinetic;             /* J                                               */
    double potential;           /* J, gravity relative to y = 0                    */

    float lowest;               /* lowest node height, m                           */
    int floorContacts;          /* active contacts with the floor                  */
    float floorForce;           /* N                                               */

    /*
     * Static stability: signed distance from the centre's projection on
     * the floor to the edge of the floor contacts' convex hull (> 0:
     * inside, the pose can hold; < 0: outside, it could not).
     */
    float supportMargin;        /* m                                               */

} LabState;

typedef void (*LabStepCallback)(PhysicsWorld *world, int body, int step, void *user);

/* Workshop room, default settings. */
void lab_room(PhysicsWorld *world);

int lab_spawn(PhysicsWorld *world, WorkshopObject object, Vec3 position, Quat orientation);

LabState lab_state(const PhysicsWorld *world, int body);

void lab_print(FILE *out, const char *label, const LabState *state);

/* Steps once; the callback (may be NULL) sees it. */
void lab_step(PhysicsWorld *world, int body, LabStepCallback callback, void *user);

/*
 * Steps until the body has rested for 0.5 s (speed < 5 mm/s, spin
 * < 0.05 rad/s) or maxSeconds have passed. Returns true if it rests;
 * *seconds receives the time taken.
 */
bool lab_settle(PhysicsWorld *world, int body, float maxSeconds, float *seconds, LabStepCallback callback, void *user);

/* Instantaneous impulse J (N s) at a world point of the body (rigid body response). */
void lab_impulse(PhysicsWorld *world, int body, Vec3 point, Vec3 impulse);

/* Sets the body's velocity and spin (world, about its centre). */
void lab_throw(PhysicsWorld *world, int body, Vec3 velocity, Vec3 spin);

/* A random surface point of the body on its upper half (for impulses). */
Vec3 lab_upper_surface_point(const PhysicsWorld *world, int body, unsigned int *seed);

float lab_random(unsigned int *seed, float lo, float hi);

#endif
