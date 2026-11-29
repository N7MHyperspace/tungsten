#include "sound/modal.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "physics/neohookean.h"
#include "physics/solver.h"

/* ---------------------------------------------------------------- */
/* Dense symmetric eigensolver (Numerical Recipes tred2 + tqli)        */
/* ---------------------------------------------------------------- */

/* Householder reduction of a (n x n, row-major) to tridiagonal form; a
 * becomes the orthogonal transformation, d the diagonal, e the off. */
static void tridiagonalize(double *a, int n, double *d, double *e)
{
#define A(i, j) a[(size_t)(i) * (size_t)n + (size_t)(j)]

    for (int i = n - 1; i > 0; --i)
    {
        int l = i - 1;
        double h = 0.0;
        double scale = 0.0;

        if (l > 0)
        {
            for (int k = 0; k <= l; ++k)
                scale += fabs(A(i, k));

            if (scale == 0.0)
            {
                e[i] = A(i, l);
            }
            else
            {
                for (int k = 0; k <= l; ++k)
                {
                    A(i, k) /= scale;
                    h += A(i, k) * A(i, k);
                }

                double f = A(i, l);
                double g = f >= 0.0 ? -sqrt(h) : sqrt(h);

                e[i] = scale * g;
                h -= f * g;
                A(i, l) = f - g;
                f = 0.0;

                for (int j = 0; j <= l; ++j)
                {
                    A(j, i) = A(i, j) / h;
                    g = 0.0;

                    for (int k = 0; k <= j; ++k)
                        g += A(j, k) * A(i, k);

                    for (int k = j + 1; k <= l; ++k)
                        g += A(k, j) * A(i, k);

                    e[j] = g / h;
                    f += e[j] * A(i, j);
                }

                double hh = f / (h + h);

                for (int j = 0; j <= l; ++j)
                {
                    f = A(i, j);
                    e[j] = g = e[j] - hh * f;

                    for (int k = 0; k <= j; ++k)
                        A(j, k) -= f * e[k] + g * A(i, k);
                }
            }
        }
        else
        {
            e[i] = A(i, l);
        }

        d[i] = h;
    }

    d[0] = 0.0;
    e[0] = 0.0;

    for (int i = 0; i < n; ++i)
    {
        int l = i - 1;

        if (d[i] != 0.0)
        {
            for (int j = 0; j <= l; ++j)
            {
                double g = 0.0;

                for (int k = 0; k <= l; ++k)
                    g += A(i, k) * A(k, j);

                for (int k = 0; k <= l; ++k)
                    A(k, j) -= g * A(k, i);
            }
        }

        d[i] = A(i, i);
        A(i, i) = 1.0;

        for (int j = 0; j <= l; ++j)
            A(j, i) = A(i, j) = 0.0;
    }
#undef A
}

/* QL with implicit shifts on the tridiagonal matrix; eigenvectors in z. */
static bool tridiagonal_ql(double *d, double *e, int n, double *z)
{
#define Z(i, j) z[(size_t)(i) * (size_t)n + (size_t)(j)]

    for (int i = 1; i < n; ++i)
        e[i - 1] = e[i];

    e[n - 1] = 0.0;

    for (int l = 0; l < n; ++l)
    {
        int iterations = 0;
        int m;

        do
        {
            for (m = l; m < n - 1; ++m)
            {
                double dd = fabs(d[m]) + fabs(d[m + 1]);

                if (fabs(e[m]) <= 1.0e-15 * dd)
                    break;
            }

            if (m != l)
            {
                if (iterations++ == 60)
                    return false;

                double g = (d[l + 1] - d[l]) / (2.0 * e[l]);
                double r = hypot(g, 1.0);

                g = d[m] - d[l] + e[l] / (g + (g >= 0.0 ? fabs(r) : -fabs(r)));

                double s = 1.0;
                double c = 1.0;
                double p = 0.0;
                int i;

                for (i = m - 1; i >= l; --i)
                {
                    double f = s * e[i];
                    double b = c * e[i];

                    e[i + 1] = r = hypot(f, g);

                    if (r == 0.0)
                    {
                        d[i + 1] -= p;
                        e[m] = 0.0;
                        break;
                    }

                    s = f / r;
                    c = g / r;
                    g = d[i + 1] - p;
                    r = (d[i] - g) * s + 2.0 * c * b;
                    d[i + 1] = g + (p = s * r);
                    g = c * r - b;

                    for (int k = 0; k < n; ++k)
                    {
                        f = Z(k, i + 1);
                        Z(k, i + 1) = s * Z(k, i) + c * f;
                        Z(k, i) = c * Z(k, i) - s * f;
                    }
                }

                if (r == 0.0 && i >= l)
                    continue;

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        } while (m != l);
    }
#undef Z

    return true;
}

/* ---------------------------------------------------------------- */
/* Assembly                                                           */
/* ---------------------------------------------------------------- */

bool modal_analyze(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes)
{
    memset(modes, 0, sizeof(*modes));

    const PhysicsBody *b = &world->bodies[body];
    const PhysicsMaterial *material = physics_material_get(b->material);

    int n = 3 * b->nodeCount;

    double *K = calloc((size_t)n * (size_t)n, sizeof(double));
    double *d = malloc(sizeof(double) * (size_t)n);
    double *e = malloc(sizeof(double) * (size_t)n);
    double *invSqrtMass = malloc(sizeof(double) * (size_t)n);

    if (K == NULL || d == NULL || e == NULL || invSqrtMass == NULL)
    {
        free(K); free(d); free(e); free(invSqrtMass);
        return false;
    }

    /* True material (not the solver's capped stiffness). */
    float mu;
    float lambda;

    physics_material_lame(material, &mu, &lambda);

    /*
     * Element stiffness from the Neo-Hookean tangent at rest (F = I),
     * which is linear elasticity: column (a, axis) = forces for a unit
     * displacement of node a along axis.
     */
    Mat3 identity = mat3_identity();

    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
    {
        const int *v = world->tets[t];
        Vec3 grad[4];

        physics_tet_shape_gradients(world, t, grad);

        float volume = world->restVolumeReference[t];

        for (int a = 0; a < 4; ++a)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                Vec3 unit = vec3(axis == 0, axis == 1, axis == 2);

                Mat3 dF = mat3_outer(unit, grad[a]);
                Mat3 dP = neohookean_stress_differential_exact(identity, dF, mu, lambda);

                int column = 3 * (v[a] - b->firstNode) + axis;

                for (int c = 0; c < 4; ++c)
                {
                    Vec3 force = vec3_scale(mat3_mul_vec(dP, grad[c]), volume);
                    int row = 3 * (v[c] - b->firstNode);

                    K[(size_t)(row + 0) * (size_t)n + (size_t)column] += force.x;
                    K[(size_t)(row + 1) * (size_t)n + (size_t)column] += force.y;
                    K[(size_t)(row + 2) * (size_t)n + (size_t)column] += force.z;
                }
            }
        }
    }

    /* Mass-normalize: A = M^-1/2 K M^-1/2 (lumped M). */
    for (int i = 0; i < b->nodeCount; ++i)
        for (int axis = 0; axis < 3; ++axis)
            invSqrtMass[3 * i + axis] = 1.0 / sqrt((double)world->mass[b->firstNode + i]);

    for (int r = 0; r < n; ++r)
        for (int c = 0; c < n; ++c)
            K[(size_t)r * (size_t)n + (size_t)c] *= invSqrtMass[r] * invSqrtMass[c];

    /* Symmetrize against rounding. */
    for (int r = 0; r < n; ++r)
        for (int c = r + 1; c < n; ++c)
        {
            double average = 0.5 * (K[(size_t)r * (size_t)n + (size_t)c] + K[(size_t)c * (size_t)n + (size_t)r]);
            K[(size_t)r * (size_t)n + (size_t)c] = K[(size_t)c * (size_t)n + (size_t)r] = average;
        }

    tridiagonalize(K, n, d, e);

    bool ok = tridiagonal_ql(d, e, n, K);

    if (ok)
    {
        /* Sort eigenvalue indices ascending. */
        int *order = malloc(sizeof(int) * (size_t)n);

        for (int i = 0; i < n; ++i)
            order[i] = i;

        for (int i = 1; i < n; ++i)
        {
            int key = order[i];
            int j = i - 1;

            while (j >= 0 && d[order[j]] > d[key])
            {
                order[j + 1] = order[j];
                --j;
            }

            order[j + 1] = key;
        }

        /* Rigid modes: the six (near) zero eigenvalues. */
        double largest = fabs(d[order[n - 1]]);

        modes->body = body;
        modes->nodeCount = b->nodeCount;

        for (int k = 0; k < n && modes->modeCount < MODAL_MAX_MODES; ++k)
        {
            double eigenvalue = d[order[k]];

            if (k < 6 || eigenvalue <= 1.0e-9 * largest)
                continue;

            double frequency = sqrt(eigenvalue) / (2.0 * 3.14159265358979323846);

            if (frequency > maxFrequency)
                break;

            int m = modes->modeCount++;

            modes->frequency[m] = (float)frequency;
            modes->shape[m] = malloc(sizeof(float) * (size_t)n);

            /* phi = M^-1/2 y (y orthonormal) -> phi^T M phi = 1. */
            for (int i = 0; i < n; ++i)
                modes->shape[m][i] = (float)(K[(size_t)i * (size_t)n + (size_t)order[k]] * invSqrtMass[i]);
        }

        free(order);
    }

    free(K); free(d); free(e); free(invSqrtMass);

    if (!ok)
        return false;

    /* Radiation: rms normal velocity of the surface for unit modal velocity. */
    double area = 0.0;

    for (int f = b->firstTriangle; f < b->firstTriangle + b->triangleCount; ++f)
    {
        const int *t = world->triangles[f];
        Vec3 p0 = world->position[t[0]];
        Vec3 cross = vec3_cross(vec3_sub(world->position[t[1]], p0), vec3_sub(world->position[t[2]], p0));
        area += 0.5 * vec3_length(cross);
    }

    modes->surfaceArea = (float)area;

    for (int m = 0; m < modes->modeCount; ++m)
    {
        double sum = 0.0;

        for (int f = b->firstTriangle; f < b->firstTriangle + b->triangleCount; ++f)
        {
            const int *t = world->triangles[f];
            Vec3 p0 = world->position[t[0]];
            Vec3 cross = vec3_cross(vec3_sub(world->position[t[1]], p0), vec3_sub(world->position[t[2]], p0));
            float triangleArea = 0.5f * vec3_length(cross);
            Vec3 normal = vec3_normalize(cross);

            for (int k = 0; k < 3; ++k)
            {
                int local = t[k] - b->firstNode;
                Vec3 phi = vec3(modes->shape[m][3 * local], modes->shape[m][3 * local + 1],
                                modes->shape[m][3 * local + 2]);
                float normalVelocity = vec3_dot(phi, normal);

                sum += (triangleArea / 3.0f) * normalVelocity * normalVelocity;
            }
        }

        modes->surfaceNormalRms[m] = area > 0.0 ? (float)sqrt(sum / area) : 0.0f;
    }

    return true;
}

void modal_free(BodyModes *modes)
{
    for (int m = 0; m < MODAL_MAX_MODES; ++m)
        free(modes->shape[m]);

    memset(modes, 0, sizeof(*modes));
}
