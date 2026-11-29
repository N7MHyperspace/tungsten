#ifndef TUNGSTEN_PHYSICS_WORLD_H
#define TUNGSTEN_PHYSICS_WORLD_H

#include <stdbool.h>

#include "core/math3d.h"
#include "physics/mat3.h"
#include "physics/material.h"

/*
 * The physics world: soft bodies made of tetrahedra in a closed room.
 *
 * The world owns all simulation state (nodes, elements, surfaces,
 * contacts, drag spring). Solvers only own their caches, so they are
 * interchangeable at any time: physics_world_set_solver() switches
 * algorithm without changing the state.
 *
 * Units: SI (m, kg, s, N, Pa, J). y is up.
 */

#define PHYSICS_MAX_BODIES 32

typedef enum
{
    PHYSICS_SOLVER_XPBD,        /* XPBD with Neo-Hookean constraints, small steps   */
    PHYSICS_SOLVER_IMPLICIT,    /* implicit energy-momentum (discrete gradient)     */
    PHYSICS_SOLVER_VBD,         /* Vertex Block Descent (implicit Euler)            */

    PHYSICS_SOLVER_COUNT

} PhysicsSolverKind;

typedef struct
{
    /* XPBD */
    int xpbdSubsteps;

    /*
     * XPBD is an elastodynamics integrator only while every element's
     * vibration is resolved by the substep (omega h <= this factor);
     * stiffer, it turns into a projection whose residual strains carry
     * meaningless energy. Each body's Young's modulus is capped at
     * rho (factor L / h)^2 (L = element size, h = substep).
     */
    float xpbdResolution;
    float nominalStep;              /* world step used for the cap, s        */

    /* Implicit energy-momentum */
    int newtonIterations;
    int maxStepSplits;              /* halvings of a non-converging step       */
    int cgIterations;
    float cgTolerance;              /* relative residual                       */

    /* VBD */
    int vbdSubsteps;
    int vbdIterations;

    /*
     * Upper limit on Young's modulus used by the implicit and VBD
     * solvers (0 = none). Their iterative solves converge slowly on
     * metal-like stiffness; above the limit a body behaves as if
     * made of a softer material of the same density. VBD needs a lower
     * limit: Gauss-Seidel moves whole bodies only slowly when each
     * vertex is held by stiff neighbours (e.g. under the drag spring).
     */
    float stiffnessLimit;           /* Pa, implicit energy-momentum            */
    float vbdStiffnessLimit;        /* Pa, Vertex Block Descent                */

    /*
     * Upper limit on Poisson's ratio for the same solvers. Nearly
     * incompressible materials (rubber, nu = 0.49) make the bulk
     * stiffness ~50x the shear stiffness ("volumetric locking"): the
     * Newton and block solves then converge very slowly. Above the
     * limit the volume is allowed to change slightly more than in
     * reality.
     */
    float poissonLimit;

    bool materialDamping;           /* internal damping from the loss factor   */
    bool friction;
    bool restitution;               /* contact bounce from the pair's e        */

    /*
     * Energy guard (all solvers): a step may never end with more
     * mechanical energy than it started with. Unconverged iterations and
     * contacts that start penetrating can create energy; such a step is
     * projected back onto its starting energy level (Hairer, Lubich &
     * Wanner, Geometric Numerical Integration, IV.4). On by default.
     */
    bool energyProjection;

    float contactThickness;         /* gap kept between surfaces, m            */
    float contactStiffness;         /* penalty, x (node mass / h^2)            */

} PhysicsSettings;

typedef struct
{
    PhysicsMaterialId material;
    Vec3 color;

    int firstNode, nodeCount;
    int firstTet, tetCount;
    int firstTriangle, triangleCount;

    float mass;                     /* kg                                      */

} PhysicsBody;

typedef enum
{
    PHYSICS_CONTACT_PLANE,          /* node against a room wall                */
    PHYSICS_CONTACT_TRIANGLE        /* node against another body's surface     */

} PhysicsContactKind;

/*
 * A contact candidate found for this step: node `node` must stay at
 * least `thickness` in front of a wall plane or a surface triangle
 * (barycentric point `bary` of `triangle`), along `normal`.
 */
typedef struct
{
    PhysicsContactKind kind;

    int node;
    int triangle;                   /* PHYSICS_CONTACT_TRIANGLE                */
    float bary[3];
    int plane;                      /* PHYSICS_CONTACT_PLANE: 0..5             */

    Vec3 normal;                    /* pushes the node away                    */

    /* Pair properties from the contact model. */
    float staticFriction;
    float kineticFriction;
    float restitution;

    /* Results of the last step (for audio and diagnostics). */
    float normalForce;              /* N                                       */
    float slipSpeed;                /* m/s                                     */
    float frictionPower;            /* W, friction work actually done          */
    float approachSpeed;            /* m/s, closing speed at first touch       */
    bool active;                    /* touching during the step                */

} PhysicsContact;

typedef struct
{
    bool active;

    int body;
    int triangle;
    float bary[3];                  /* grabbed point on that triangle          */

    Vec3 target;                    /* where the spring pulls, m               */

    float stiffness;                /* N/m                                     */
    float damping;                  /* N*s/m                                   */

} PhysicsDrag;

/*
 * Thermal state of the room and the energy books.
 *
 * Energy conservation: kinetic + potential + elastic + spring energy
 * (mechanical), plus heat stored in the bodies and the room air, plus
 * heat that has left into the walls (a large reservoir at constant
 * temperature), equals the initial total plus what the user put in
 * (drag work, heat gun).
 */
typedef struct
{
    bool enabled;

    float ambient;                  /* initial temperature of everything, K  */
    float wallTemperature;          /* walls: constant (large reservoir), K  */
    double airTemperature;          /* room air, K                           */
    float airHeatCapacity;          /* J/K                                    */

    float convection;               /* surface to air, W/(m^2 K)             */
    bool radiation;                 /* surface radiation to the walls        */
    float wallConvection;           /* air to walls, W/(m^2 K)               */

    /* Books, J (cumulative since the start). */
    double heatToWalls;             /* conduction + radiation + air-to-wall  */
    double workInput;               /* drag spring moved by the user         */
    double heatInput;               /* heat gun                              */
    double numericalError;          /* energy solvers created, cumulative    */
    double guardRemoved;            /* of which the energy guard removed, J  */

    /*
     * Dissipated mechanical energy not yet turned into heat. Solver
     * energy fluctuations (negative dissipation) are owed here and
     * repaid by later dissipation, instead of being taken from the heat.
     */
    double pending;

    /* Last step, W. */
    float frictionPower;
    float dampingPower;
    float residualPower;            /* impacts and solver dissipation        */

} PhysicsThermal;

/* Heat gun: deposits power on a surface point while active. */
typedef struct
{
    bool active;
    int triangle;
    float bary[3];
    float power;                    /* W */

} PhysicsHeater;

typedef struct
{
    float kinetic;                  /* J */
    float gravitational;            /* J, relative to y = 0 */
    float elastic;                  /* J */
    float contact;                  /* J, penalty springs */
    float drag;                     /* J, drag spring */
    float total;                    /* mechanical total */

    double heat;                    /* J, stored in bodies and air above ambient */
    double balance;                 /* mechanical + heat + to walls + pending
                                       - inputs: constant when energy is
                                       conserved */

} PhysicsEnergy;

struct PhysicsSolver;

typedef struct PhysicsWorld
{
    PhysicsSettings settings;

    /* Nodes */
    int nodeCount;
    int nodeCapacity;
    Vec3 *position;
    Vec3 *velocity;
    Vec3 *previous;                 /* position at the start of the step       */
    float *mass;
    float *inverseMass;
    int *nodeBody;
    unsigned char *surfaceNode;     /* 1 if on a boundary triangle             */
    double *temperature;            /* K (double: heat books need ~1e-6 K)     */
    float *heatCapacity;            /* J/K (lumped m c_p)                      */

    /* Tetrahedra */
    int tetCount;
    int tetCapacity;
    int (*tets)[4];
    Mat3 *restInverse;              /* Dm^-1 at the current temperature        */
    float *restVolume;              /* m^3 at the current temperature          */
    int *tetBody;

    /* Reference shape (at the ambient temperature) */
    Mat3 *restInverseReference;
    float *restVolumeReference;

    /*
     * Effective material of each element (temperature dependent, with
     * the active solver's stiffness limits applied). Solvers read these.
     */
    float *tetMu;                   /* Pa                                      */
    float *tetLambda;               /* Pa                                      */
    float *tetBeta;                 /* stiffness-proportional damping, s       */

    /* Boundary triangles */
    int triangleCount;
    int triangleCapacity;
    int (*triangles)[3];
    int *triangleBody;

    PhysicsBody bodies[PHYSICS_MAX_BODIES];
    int bodyCount;

    /* Environment */
    Vec3 gravity;                   /* m/s^2                                   */
    Vec3 boundsMin;                 /* room                                    */
    Vec3 boundsMax;
    PhysicsMaterialId boundaryMaterial;

    /* Contacts of the current step */
    PhysicsContact *contacts;
    int contactCount;
    int contactCapacity;

    PhysicsDrag drag;
    PhysicsHeater heater;
    PhysicsThermal thermal;

    PhysicsSolverKind solverKind;
    struct PhysicsSolver *solver;

    double time;                    /* simulated, s                            */

} PhysicsWorld;

PhysicsSettings physics_default_settings(void);

bool physics_world_init(PhysicsWorld *world, Vec3 boundsMin, Vec3 boundsMax);
void physics_world_destroy(PhysicsWorld *world);

/* Removes every body (keeps settings, room and solver choice). */
void physics_world_clear(PhysicsWorld *world);

/*
 * Adds a box-shaped soft body (tetrahedra of about `cellSize`).
 * Returns the body index, or -1.
 */
int physics_world_add_box(
    PhysicsWorld *world,
    Vec3 center,
    Vec3 size,
    Quat orientation,
    float cellSize,
    PhysicsMaterialId material,
    Vec3 color
);

/* Chooses the solver; the state is kept, only the algorithm changes. */
bool physics_world_set_solver(PhysicsWorld *world, PhysicsSolverKind kind);

const char *physics_solver_name(PhysicsSolverKind kind);

/* Advances by `dt` seconds. */
void physics_world_step(PhysicsWorld *world, float dt);

void physics_world_energy(const PhysicsWorld *world, PhysicsEnergy *energy);

/* Young's modulus a solver should use for this material. */
float physics_world_young_modulus(
    const PhysicsWorld *world,
    PhysicsMaterialId material,
    bool limited
);

/* Lame parameters of a body as seen by a solver. */
void physics_world_body_lame(
    const PhysicsWorld *world,
    int body,
    bool limited,
    float *mu,
    float *lambda
);

/* Deformation gradient F = Ds Dm^-1 of tetrahedron t. */
Mat3 physics_world_deformation(const PhysicsWorld *world, const Vec3 *positions, int tet);

/* Picking */
typedef struct
{
    int body;
    int triangle;
    float bary[3];
    float distance;                 /* along the ray, m                        */
    Vec3 point;

} PhysicsRayHit;

bool physics_world_raycast(
    const PhysicsWorld *world,
    Vec3 origin,
    Vec3 direction,
    PhysicsRayHit *hit
);

/* Drag spring: grab a surface point, move its target, release. */
void physics_world_drag_begin(PhysicsWorld *world, const PhysicsRayHit *hit);
void physics_world_drag_move(PhysicsWorld *world, Vec3 target);
void physics_world_drag_end(PhysicsWorld *world);

/* Points the heat gun at a surface point, or switches it off. */
void physics_world_heat(PhysicsWorld *world, const PhysicsRayHit *hit, float power);
void physics_world_heat_off(PhysicsWorld *world);

/* Temperature extremes of all nodes, K. */
void physics_world_temperature_range(const PhysicsWorld *world, float *minimum, float *maximum);

/* Current position of the grabbed point. */
Vec3 physics_world_drag_point(const PhysicsWorld *world);

#endif
