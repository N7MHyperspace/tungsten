#include "physics/neohookean.h"

float neohookean_energy(Mat3 F, float mu, float lambda)
{
    float ic = mat3_ddot(F, F);
    float j = mat3_determinant(F);

    return 0.5f * mu * (ic - 3.0f) - mu * (j - 1.0f) +
           0.5f * lambda * (j - 1.0f) * (j - 1.0f);
}

Mat3 neohookean_stress(Mat3 F, float mu, float lambda)
{
    float j = mat3_determinant(F);

    return mat3_add(mat3_scale(F, mu),
                    mat3_scale(mat3_cofactor(F), lambda * (j - 1.0f) - mu));
}

Mat3 neohookean_stress_differential_exact(Mat3 F, Mat3 dF, float mu, float lambda)
{
    Mat3 cofactor = mat3_cofactor(F);

    Vec3 f0 = mat3_column(F, 0), f1 = mat3_column(F, 1), f2 = mat3_column(F, 2);
    Vec3 d0 = mat3_column(dF, 0), d1 = mat3_column(dF, 1), d2 = mat3_column(dF, 2);

    /* Derivative of the cofactor columns (f1 x f2, f2 x f0, f0 x f1). */
    Mat3 cofactorChange = mat3_columns(
        vec3_add(vec3_cross(d1, f2), vec3_cross(f1, d2)),
        vec3_add(vec3_cross(d2, f0), vec3_cross(f2, d0)),
        vec3_add(vec3_cross(d0, f1), vec3_cross(f0, d1)));

    float j = mat3_determinant(F);

    return mat3_add(mat3_add(mat3_scale(dF, mu),
                             mat3_scale(cofactor, lambda * mat3_ddot(cofactor, dF))),
                    mat3_scale(cofactorChange, lambda * (j - 1.0f) - mu));
}

Mat3 neohookean_deformation_rate(Mat3 F, Mat3 dF)
{
    /*
     * Spatial velocity gradient L = dF F^-1; its symmetric part D is the
     * rate of deformation, its skew part the spin. D F is dF without the
     * spin: a rigid rotation gives zero.
     */
    Mat3 l = mat3_mul(dF, mat3_inverse(F));
    Mat3 d = mat3_scale(mat3_add(l, mat3_transpose(l)), 0.5f);

    return mat3_mul(d, F);
}

Mat3 neohookean_stress_differential(Mat3 F, Mat3 dF, float mu, float lambda)
{
    Mat3 cofactor = mat3_cofactor(F);

    return mat3_add(mat3_scale(dF, mu),
                    mat3_scale(cofactor, lambda * mat3_ddot(cofactor, dF)));
}
