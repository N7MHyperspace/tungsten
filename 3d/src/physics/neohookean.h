#ifndef TUNGSTEN_NEOHOOKEAN_H
#define TUNGSTEN_NEOHOOKEAN_H

/*
 * Stable Neo-Hookean hyperelasticity (Smith, de Goes, Kim 2018):
 *
 *   Psi(F) = mu/2 (I_C - 3) - mu (J - 1) + lambda/2 (J - 1)^2
 *
 * with I_C = tr(F^T F), J = det F. Zero energy and stress at rest,
 * well behaved under large compression and even inversion (J < 0).
 * Shared by all solvers so they simulate the same material.
 */

#include "physics/mat3.h"

/* Strain energy density, J/m^3. */
float neohookean_energy(Mat3 F, float mu, float lambda);

/* First Piola-Kirchhoff stress P = dPsi/dF, Pa. */
Mat3 neohookean_stress(Mat3 F, float mu, float lambda);

/*
 * Gauss-Newton stiffness: the change of stress for a change of
 * deformation dF, keeping the positive semi-definite part
 *   dP = mu dF + lambda (cof F : dF) cof F
 * (the curvature of J is dropped). Used by the Newton and block
 * descent solvers, which need a PSD Hessian.
 */
Mat3 neohookean_stress_differential(Mat3 F, Mat3 dF, float mu, float lambda);

/*
 * Exact stiffness: dP = mu dF + lambda (cof F : dF) cof F
 *                       + (lambda (J - 1) - mu) d(cof F)[dF].
 * Symmetric but possibly indefinite under large deformation; used
 * where fast (quadratic) Newton convergence matters.
 */
Mat3 neohookean_stress_differential_exact(Mat3 F, Mat3 dF, float mu, float lambda);

/*
 * The part of a deformation-gradient rate dF that is deformation, not
 * rotation: sym(dF F^-1) F. Damping must act on this only; the simplified
 * stress differential applied to the full dF also resisted rigid
 * spinning (a thrown soft gel pad lost 91% of its spin in 1 s).
 */
Mat3 neohookean_deformation_rate(Mat3 F, Mat3 dF);

#endif
