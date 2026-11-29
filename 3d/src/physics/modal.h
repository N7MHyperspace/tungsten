#ifndef TUNGSTEN_MODAL_H
#define TUNGSTEN_MODAL_H

#include <stdbool.h>

#include "physics/world.h"

/*
 * Vibration modes of a soft body, for sound.
 *
 * The solver cannot provide audible vibration (it steps at 60 Hz and
 * runs with capped stiffness), so each body gets a linear modal model
 * of its own tetrahedral mesh with the TRUE material: stiffness K from
 * linear elasticity at rest (the Neo-Hookean tangent at F = I), lumped
 * mass M, and the generalized eigenproblem K phi = w^2 M phi solved
 * densely (M^-1/2 K M^-1/2, Householder + QL) for small bodies, by
 * shift-invert Lanczos with a banded factorization for large ones.
 * Each element uses its own material (composite bodies). The six rigid modes are
 * skipped; the lowest elastic modes are kept, mass-normalized.
 */

#define MODAL_MAX_MODES 24

/* Bodies with more dofs use subspace iteration instead of the dense solver. */
#define MODAL_DENSE_LIMIT 400

typedef struct BodyModes
{
    int body;
    int nodeCount;                  /* nodes of the body (first = body.firstNode) */

    int modeCount;
    float frequency[MODAL_MAX_MODES];   /* Hz, at the reference temperature       */

    /* Mode shapes: shape[m][3 * localNode + axis], mass-normalized
     * (phi^T M phi = 1), in the body's rest frame (world->restOffset). */
    float *shape[MODAL_MAX_MODES];

    /* Radiation: rms normal velocity of the surface per unit modal velocity. */
    float surfaceNormalRms[MODAL_MAX_MODES];
    float surfaceArea;              /* m^2                                         */

    int iterations;                 /* subspace iterations used (0 = dense)        */

} BodyModes;

/* Modes of `body` below `maxFrequency` (Hz). Returns false on failure. */
bool modal_analyze(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes);

/* Reference: always the dense solver (slow for large bodies; tests). */
bool modal_analyze_dense(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes);

/* Second reference: subspace iteration (slower than Lanczos; tests). */
bool modal_analyze_subspace(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes);

void modal_free(BodyModes *modes);

#endif
