#ifndef TUNGSTEN_MAT3_H
#define TUNGSTEN_MAT3_H

/*
 * 3x3 matrices for continuum mechanics (deformation gradients,
 * stresses, Hessian blocks). Column-major: m[column * 3 + row].
 * Header-only, single precision.
 */

#include "core/math3d.h"

typedef struct { float m[9]; } Mat3;

static inline Mat3 mat3_zero(void) { Mat3 r = {{0}}; return r; }

static inline Mat3 mat3_identity(void)
{
    Mat3 r = {{0}};
    r.m[0] = r.m[4] = r.m[8] = 1.0f;
    return r;
}

static inline Mat3 mat3_columns(Vec3 a, Vec3 b, Vec3 c)
{
    return (Mat3){{a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z}};
}

static inline Vec3 mat3_column(Mat3 a, int c)
{
    return vec3(a.m[c * 3], a.m[c * 3 + 1], a.m[c * 3 + 2]);
}

static inline Vec3 mat3_row(Mat3 a, int r)
{
    return vec3(a.m[r], a.m[3 + r], a.m[6 + r]);
}

static inline Mat3 mat3_add(Mat3 a, Mat3 b)
{
    Mat3 r;
    for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] + b.m[i];
    return r;
}

static inline Mat3 mat3_scale(Mat3 a, float s)
{
    Mat3 r;
    for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] * s;
    return r;
}

static inline Mat3 mat3_mul(Mat3 a, Mat3 b)
{
    Mat3 r;
    for (int c = 0; c < 3; ++c)
        for (int row = 0; row < 3; ++row)
            r.m[c * 3 + row] = a.m[row] * b.m[c * 3] +
                               a.m[3 + row] * b.m[c * 3 + 1] +
                               a.m[6 + row] * b.m[c * 3 + 2];
    return r;
}

static inline Vec3 mat3_mul_vec(Mat3 a, Vec3 v)
{
    return vec3(a.m[0] * v.x + a.m[3] * v.y + a.m[6] * v.z,
                a.m[1] * v.x + a.m[4] * v.y + a.m[7] * v.z,
                a.m[2] * v.x + a.m[5] * v.y + a.m[8] * v.z);
}

static inline Mat3 mat3_transpose(Mat3 a)
{
    return (Mat3){{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}};
}

static inline float mat3_determinant(Mat3 a)
{
    return vec3_dot(mat3_column(a, 0), vec3_cross(mat3_column(a, 1), mat3_column(a, 2)));
}

/* Cofactor matrix: d det(A) / dA = det(A) A^-T (defined for singular A). */
static inline Mat3 mat3_cofactor(Mat3 a)
{
    Vec3 c0 = mat3_column(a, 0);
    Vec3 c1 = mat3_column(a, 1);
    Vec3 c2 = mat3_column(a, 2);

    return mat3_columns(vec3_cross(c1, c2), vec3_cross(c2, c0), vec3_cross(c0, c1));
}

static inline Mat3 mat3_inverse(Mat3 a)
{
    float det = mat3_determinant(a);

    return mat3_scale(mat3_transpose(mat3_cofactor(a)), det != 0.0f ? 1.0f / det : 0.0f);
}

/* Frobenius inner product A : B. */
static inline float mat3_ddot(Mat3 a, Mat3 b)
{
    float s = 0.0f;
    for (int i = 0; i < 9; ++i) s += a.m[i] * b.m[i];
    return s;
}

/* a b^T */
static inline Mat3 mat3_outer(Vec3 a, Vec3 b)
{
    return mat3_columns(vec3_scale(a, b.x), vec3_scale(a, b.y), vec3_scale(a, b.z));
}

/* Solves A x = b for a symmetric positive 3x3 block; false if singular. */
static inline int mat3_solve(Mat3 a, Vec3 b, Vec3 *x)
{
    float det = mat3_determinant(a);

    if (!(fabsf(det) > 1.0e-30f))
        return 0;

    *x = mat3_mul_vec(mat3_scale(mat3_transpose(mat3_cofactor(a)), 1.0f / det), b);

    return 1;
}

#endif
