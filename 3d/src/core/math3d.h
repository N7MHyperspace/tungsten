#ifndef TUNGSTEN_MATH3D_H
#define TUNGSTEN_MATH3D_H

/*
 * Small 3D math library: vectors, quaternions and 4x4 matrices.
 * Header-only, single precision, right-handed, y up.
 * Matrices are column-major (OpenGL convention): m[column * 4 + row].
 */

#include <math.h>

#define TG_PI 3.14159265358979323846f

typedef struct { float x, y, z; } Vec3;
typedef struct { float x, y, z, w; } Quat;
typedef struct { float m[16]; } Mat4;

/* ---------------------------------------------------------------- */
/* Scalars                                                            */
/* ---------------------------------------------------------------- */

static inline float tg_clampf(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : value > maximum ? maximum : value;
}

static inline float tg_radians(float degrees)
{
    return degrees * (TG_PI / 180.0f);
}

/* ---------------------------------------------------------------- */
/* Vec3                                                               */
/* ---------------------------------------------------------------- */

static inline Vec3 vec3(float x, float y, float z) { return (Vec3){x, y, z}; }

static inline Vec3 vec3_add(Vec3 a, Vec3 b) { return vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline Vec3 vec3_sub(Vec3 a, Vec3 b) { return vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline Vec3 vec3_scale(Vec3 a, float s) { return vec3(a.x * s, a.y * s, a.z * s); }
static inline Vec3 vec3_mul(Vec3 a, Vec3 b) { return vec3(a.x * b.x, a.y * b.y, a.z * b.z); }
static inline Vec3 vec3_neg(Vec3 a) { return vec3(-a.x, -a.y, -a.z); }

static inline float vec3_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static inline Vec3 vec3_cross(Vec3 a, Vec3 b)
{
    return vec3(a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
}

static inline float vec3_length(Vec3 a) { return sqrtf(vec3_dot(a, a)); }

static inline Vec3 vec3_normalize(Vec3 a)
{
    float length = vec3_length(a);

    return length > 0.0f ? vec3_scale(a, 1.0f / length) : vec3(0.0f, 0.0f, 0.0f);
}

static inline Vec3 vec3_madd(Vec3 a, Vec3 b, float s)
{
    return vec3(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s);
}

static inline Vec3 vec3_clamp(Vec3 a, Vec3 minimum, Vec3 maximum)
{
    return vec3(tg_clampf(a.x, minimum.x, maximum.x),
                tg_clampf(a.y, minimum.y, maximum.y),
                tg_clampf(a.z, minimum.z, maximum.z));
}

/* ---------------------------------------------------------------- */
/* Quat (unit quaternions for rotations)                              */
/* ---------------------------------------------------------------- */

static inline Quat quat_identity(void) { return (Quat){0.0f, 0.0f, 0.0f, 1.0f}; }

static inline Quat quat_axis_angle(Vec3 axis, float angle)
{
    Vec3 n = vec3_normalize(axis);
    float s = sinf(angle * 0.5f);

    return (Quat){n.x * s, n.y * s, n.z * s, cosf(angle * 0.5f)};
}

static inline Quat quat_mul(Quat a, Quat b)
{
    return (Quat){
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

static inline Vec3 quat_rotate(Quat q, Vec3 v)
{
    Vec3 u = vec3(q.x, q.y, q.z);
    Vec3 t = vec3_scale(vec3_cross(u, v), 2.0f);

    return vec3_add(vec3_add(v, vec3_scale(t, q.w)), vec3_cross(u, t));
}

/* ---------------------------------------------------------------- */
/* Mat4                                                               */
/* ---------------------------------------------------------------- */

static inline Mat4 mat4_identity(void)
{
    Mat4 r = {{0}};

    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;

    return r;
}

static inline Mat4 mat4_mul(Mat4 a, Mat4 b)
{
    Mat4 r;

    for (int column = 0; column < 4; ++column)
    {
        for (int row = 0; row < 4; ++row)
        {
            float sum = 0.0f;

            for (int k = 0; k < 4; ++k)
                sum += a.m[k * 4 + row] * b.m[column * 4 + k];

            r.m[column * 4 + row] = sum;
        }
    }

    return r;
}

/* OpenGL-style perspective projection (depth -1..1). */
static inline Mat4 mat4_perspective(float fovY, float aspect, float zNear, float zFar)
{
    float f = 1.0f / tanf(fovY * 0.5f);

    Mat4 r = {{0}};

    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = (zFar + zNear) / (zNear - zFar);
    r.m[11] = -1.0f;
    r.m[14] = 2.0f * zFar * zNear / (zNear - zFar);

    return r;
}

/* View matrix from an eye position and orthonormal camera axes. */
static inline Mat4 mat4_view(Vec3 eye, Vec3 right, Vec3 up, Vec3 forward)
{
    Mat4 r = mat4_identity();

    r.m[0] = right.x;    r.m[4] = right.y;    r.m[8]  = right.z;
    r.m[1] = up.x;       r.m[5] = up.y;       r.m[9]  = up.z;
    r.m[2] = -forward.x; r.m[6] = -forward.y; r.m[10] = -forward.z;

    r.m[12] = -vec3_dot(right, eye);
    r.m[13] = -vec3_dot(up, eye);
    r.m[14] = vec3_dot(forward, eye);

    return r;
}

static inline Vec3 mat4_transform_point(Mat4 a, Vec3 p)
{
    float x = a.m[0] * p.x + a.m[4] * p.y + a.m[8] * p.z + a.m[12];
    float y = a.m[1] * p.x + a.m[5] * p.y + a.m[9] * p.z + a.m[13];
    float z = a.m[2] * p.x + a.m[6] * p.y + a.m[10] * p.z + a.m[14];
    float w = a.m[3] * p.x + a.m[7] * p.y + a.m[11] * p.z + a.m[15];

    return w != 0.0f ? vec3(x / w, y / w, z / w) : vec3(x, y, z);
}

#endif
