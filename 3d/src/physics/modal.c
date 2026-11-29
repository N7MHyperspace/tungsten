#include "physics/modal.h"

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

/*
 * Symmetric matrix storage: dense (row-major n x n) or lower band
 * (row i holds columns i - band .. i at a[i * (band + 1) + (i - j)]).
 */
typedef struct
{
    int n;
    int band;               /* < 0: dense */
    double *a;

} Matrix;

static void matrix_add(Matrix *m, int row, int column, double value)
{
    if (m->band < 0)
    {
        m->a[(size_t)row * (size_t)m->n + (size_t)column] += value;
        return;
    }

    if (column > row)
        return;   /* symmetric: the lower half carries everything */

    m->a[(size_t)row * (size_t)(m->band + 1) + (size_t)(row - column)] += value;
}

/*
 * Stiffness of linear elasticity at rest (the Neo-Hookean tangent at
 * F = I) with each element's TRUE material. dof(i) = 3 * order[i] + axis.
 */
static void assemble_stiffness(const PhysicsWorld *world, const PhysicsBody *b, const int *order, Matrix *k)
{
    Mat3 identity = mat3_identity();

    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
    {
        const int *v = world->tets[t];
        const PhysicsMaterial *material = physics_material_get((PhysicsMaterialId)world->tetMaterial[t]);
        float mu;
        float lambda;
        Vec3 grad[4];

        physics_material_lame(material, &mu, &lambda);
        physics_tet_shape_gradients(world, t, grad);

        float volume = world->restVolumeReference[t];

        for (int a = 0; a < 4; ++a)
            for (int axis = 0; axis < 3; ++axis)
            {
                Vec3 unit = vec3(axis == 0, axis == 1, axis == 2);
                Mat3 dP = neohookean_stress_differential_exact(identity, mat3_outer(unit, grad[a]), mu, lambda);
                int column = 3 * order[v[a] - b->firstNode] + axis;

                for (int c = 0; c < 4; ++c)
                {
                    Vec3 force = vec3_scale(mat3_mul_vec(dP, grad[c]), volume);
                    int row = 3 * order[v[c] - b->firstNode];

                    matrix_add(k, row + 0, column, force.x);
                    matrix_add(k, row + 1, column, force.y);
                    matrix_add(k, row + 2, column, force.z);
                }
            }
    }
}

/* ---------------------------------------------------------------- */
/* Banded Cholesky                                                    */
/* ---------------------------------------------------------------- */

#define BAND(m, i, j) (m)->a[(size_t)(i) * (size_t)((m)->band + 1) + (size_t)((i) - (j))]

static bool band_cholesky(Matrix *m)
{
    int n = m->n;
    int b = m->band;

    for (int i = 0; i < n; ++i)
    {
        int first = i - b > 0 ? i - b : 0;

        for (int j = first; j <= i; ++j)
        {
            double sum = BAND(m, i, j);
            int start = (i - b > j - b ? i - b : j - b);

            if (start < 0)
                start = 0;

            for (int k = start; k < j; ++k)
                sum -= BAND(m, i, k) * BAND(m, j, k);

            if (i == j)
            {
                if (sum <= 0.0)
                    return false;

                BAND(m, i, i) = sqrt(sum);
            }
            else
            {
                BAND(m, i, j) = sum / BAND(m, j, j);
            }
        }
    }

    return true;
}

static void band_solve(const Matrix *m, double *x)
{
    int n = m->n;
    int b = m->band;

    for (int i = 0; i < n; ++i)
    {
        double sum = x[i];
        int first = i - b > 0 ? i - b : 0;

        for (int k = first; k < i; ++k)
            sum -= BAND(m, i, k) * x[k];

        x[i] = sum / BAND(m, i, i);
    }

    for (int i = n - 1; i >= 0; --i)
    {
        double sum = x[i];
        int last = i + b < n - 1 ? i + b : n - 1;

        for (int k = i + 1; k <= last; ++k)
            sum -= BAND(m, k, i) * x[k];

        x[i] = sum / BAND(m, i, i);
    }
}

#undef BAND

/* Dense Cholesky in place (lower), for the small Rayleigh-Ritz problems. */
static bool dense_cholesky(double *a, int n)
{
    for (int i = 0; i < n; ++i)
        for (int j = 0; j <= i; ++j)
        {
            double sum = a[i * n + j];

            for (int k = 0; k < j; ++k)
                sum -= a[i * n + k] * a[j * n + k];

            if (i == j)
            {
                if (sum <= 0.0)
                    return false;

                a[i * n + i] = sqrt(sum);
            }
            else
            {
                a[i * n + j] = sum / a[j * n + j];
            }
        }

    return true;
}

/* ---------------------------------------------------------------- */
/* Eigensolvers                                                       */
/* ---------------------------------------------------------------- */

static void sort_ascending(const double *values, int n, int *order)
{
    for (int i = 0; i < n; ++i)
        order[i] = i;

    for (int i = 1; i < n; ++i)
    {
        int key = order[i];
        int j = i - 1;

        while (j >= 0 && values[order[j]] > values[key])
        {
            order[j + 1] = order[j];
            --j;
        }

        order[j + 1] = key;
    }
}

/*
 * Dense: eigenvalues and M-orthonormal vectors of K phi = lambda M phi
 * (lumped M) through M^-1/2 K M^-1/2. Fills `values` (ascending) and
 * `vectors` (column c at vectors[i * count + c]) for the lowest `count`.
 */
static bool eigen_dense(const PhysicsWorld *world, const PhysicsBody *b, const int *order, const double *mass,
                        int count, double *values, double *vectors)
{
    int n = 3 * b->nodeCount;
    Matrix k = {n, -1, calloc((size_t)n * (size_t)n, sizeof(double))};
    double *d = malloc(sizeof(double) * (size_t)n);
    double *e = malloc(sizeof(double) * (size_t)n);
    int *sorted = malloc(sizeof(int) * (size_t)n);
    bool ok = k.a != NULL && d != NULL && e != NULL && sorted != NULL;

    if (ok)
    {
        assemble_stiffness(world, b, order, &k);

        for (int r = 0; r < n; ++r)
            for (int c = 0; c < n; ++c)
                k.a[(size_t)r * (size_t)n + (size_t)c] /= sqrt(mass[r] * mass[c]);

        for (int r = 0; r < n; ++r)
            for (int c = r + 1; c < n; ++c)
            {
                double average = 0.5 * (k.a[(size_t)r * (size_t)n + (size_t)c] + k.a[(size_t)c * (size_t)n + (size_t)r]);
                k.a[(size_t)r * (size_t)n + (size_t)c] = k.a[(size_t)c * (size_t)n + (size_t)r] = average;
            }

        tridiagonalize(k.a, n, d, e);
        ok = tridiagonal_ql(d, e, n, k.a);
    }

    if (ok)
    {
        sort_ascending(d, n, sorted);

        for (int c = 0; c < count && c < n; ++c)
        {
            values[c] = d[sorted[c]];

            for (int i = 0; i < n; ++i)
                vectors[(size_t)i * (size_t)count + (size_t)c] =
                    k.a[(size_t)i * (size_t)n + (size_t)sorted[c]] / sqrt(mass[i]);
        }
    }

    free(k.a); free(d); free(e); free(sorted);

    return ok;
}

/*
 * Subspace iteration (Bathe) for the lowest `count` modes: block size
 * p > count, Y = (K + sigma M)^-1 M X with a banded Cholesky
 * factorization, then Rayleigh-Ritz on the block. The shift sigma makes
 * the free body's (singular) stiffness positive definite.
 */
static int lastIterations;

static bool eigen_subspace(const PhysicsWorld *world, const PhysicsBody *b, const int *order, const double *mass,
                           int band, int count, double *values, double *vectors)
{
    int n = 3 * b->nodeCount;
    int p = count + 10 < n ? count + 10 : n;

    Matrix k = {n, band, calloc((size_t)n * (size_t)(band + 1), sizeof(double))};

    double *x = malloc(sizeof(double) * (size_t)n * (size_t)p);
    double *y = malloc(sizeof(double) * (size_t)n * (size_t)p);
    double *column = malloc(sizeof(double) * (size_t)n);
    double *kr = malloc(sizeof(double) * (size_t)p * (size_t)p);
    double *mr = malloc(sizeof(double) * (size_t)p * (size_t)p);
    double *d = malloc(sizeof(double) * (size_t)p);
    double *e = malloc(sizeof(double) * (size_t)p);
    double *previous = malloc(sizeof(double) * (size_t)p);
    int *sorted = malloc(sizeof(int) * (size_t)p);

    bool ok = k.a && x && y && column && kr && mr && d && e && previous && sorted;

    if (ok)
    {
        assemble_stiffness(world, b, order, &k);

        /* Shift: a fraction of the typical K/M scale, far below the first elastic mode. */
        double diagonal = 0.0;
        double totalMass = 0.0;

        for (int i = 0; i < n; ++i)
        {
            diagonal += k.a[(size_t)i * (size_t)(band + 1)];
            totalMass += mass[i];
        }

        double sigma = 1.0e-6 * diagonal / totalMass;

        for (int i = 0; i < n; ++i)
            k.a[(size_t)i * (size_t)(band + 1)] += sigma * mass[i];

        ok = band_cholesky(&k);

        /* Start: deterministic pseudo-random block. */
        unsigned int seed = 12345u;

        for (size_t i = 0; i < (size_t)n * (size_t)p; ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            x[i] = (double)(seed >> 8) / 16777216.0 - 0.5;
        }

        for (int c = 0; c < p; ++c)
            previous[c] = 0.0;

        for (int iteration = 0; ok && iteration < 100; ++iteration)
        {
            lastIterations = iteration + 1;
            /* Y = (K + sigma M)^-1 M X, and Kr_sigma = Y^T M X. */
            for (int c = 0; c < p; ++c)
            {
                for (int i = 0; i < n; ++i)
                    column[i] = mass[i] * x[(size_t)i * (size_t)p + (size_t)c];

                band_solve(&k, column);

                for (int i = 0; i < n; ++i)
                    y[(size_t)i * (size_t)p + (size_t)c] = column[i];
            }

            for (int r = 0; r < p; ++r)
                for (int c = r; c < p; ++c)
                {
                    double ks = 0.0;
                    double ms = 0.0;

                    for (int i = 0; i < n; ++i)
                    {
                        double yr = y[(size_t)i * (size_t)p + (size_t)r];
                        ks += yr * mass[i] * x[(size_t)i * (size_t)p + (size_t)c];
                        ms += yr * mass[i] * y[(size_t)i * (size_t)p + (size_t)c];
                    }

                    /* K = (K + sigma M) - sigma M */
                    kr[r * p + c] = kr[c * p + r] = ks - sigma * ms;
                    mr[r * p + c] = mr[c * p + r] = ms;
                }

            /* Generalized p x p problem: Mr = L L^T, C = L^-1 Kr L^-T. */
            if (!dense_cholesky(mr, p))
            {
                ok = false;
                break;
            }

            /* kr <- L^-1 kr (rows), then kr <- kr L^-T (columns). */
            for (int c = 0; c < p; ++c)
                for (int r = 0; r < p; ++r)
                {
                    double sum = kr[r * p + c];

                    for (int q = 0; q < r; ++q)
                        sum -= mr[r * p + q] * kr[q * p + c];

                    kr[r * p + c] = sum / mr[r * p + r];
                }

            for (int r = 0; r < p; ++r)
                for (int c = 0; c < p; ++c)
                {
                    double sum = kr[r * p + c];

                    for (int q = 0; q < c; ++q)
                        sum -= kr[r * p + q] * mr[c * p + q];

                    kr[r * p + c] = sum / mr[c * p + c];
                }

            for (int r = 0; r < p; ++r)
                for (int c = r + 1; c < p; ++c)
                {
                    double average = 0.5 * (kr[r * p + c] + kr[c * p + r]);
                    kr[r * p + c] = kr[c * p + r] = average;
                }

            tridiagonalize(kr, p, d, e);

            if (!tridiagonal_ql(d, e, p, kr))
            {
                ok = false;
                break;
            }

            sort_ascending(d, p, sorted);

            /* Q = L^-T Z (columns sorted), X = Y Q. */
            for (int c = 0; c < p; ++c)
                for (int r = p - 1; r >= 0; --r)
                {
                    double sum = kr[r * p + sorted[c]];

                    for (int q = r + 1; q < p; ++q)
                        sum -= mr[q * p + r] * column[q];

                    column[r] = sum / mr[r * p + r];

                    if (r == 0)
                        for (int i = 0; i < p; ++i)
                            e[i] = column[i];   /* e is free here: holds Q's column */
                    if (r == 0)
                        for (int i = 0; i < n; ++i)
                        {
                            double sumY = 0.0;

                            for (int q = 0; q < p; ++q)
                                sumY += y[(size_t)i * (size_t)p + (size_t)q] * e[q];

                            x[(size_t)i * (size_t)p + (size_t)c] = sumY;
                        }
                }

            /* Converged when the wanted eigenvalues stop moving. */
            bool converged = iteration > 2;
            double largest = fabs(d[sorted[count - 1]]);

            for (int c = 0; c < count; ++c)
            {
                double value = d[sorted[c]];

                if (fabs(value - previous[c]) > 1.0e-6 * fmax(fabs(value), 1.0e-6 * largest))
                    converged = false;

                previous[c] = value;
            }

            if (converged)
                break;
        }

        if (ok)
            for (int c = 0; c < count; ++c)
            {
                values[c] = previous[c];

                for (int i = 0; i < n; ++i)
                    vectors[(size_t)i * (size_t)count + (size_t)c] = x[(size_t)i * (size_t)p + (size_t)c];
            }
    }

    free(k.a); free(x); free(y); free(column); free(kr); free(mr); free(d); free(e); free(previous); free(sorted);

    return ok;
}

/*
 * Shift-invert Lanczos (Ericsson & Ruhe) for the lowest `count` modes:
 * the operator (K + sigma M)^-1 M is self-adjoint in the M inner
 * product; its largest eigenvalues theta give the smallest
 * lambda = 1 / theta - sigma. Full reorthogonalization keeps the basis
 * clean; about three Lanczos vectors per wanted mode are enough. One
 * banded solve per vector (subspace iteration needs one per block
 * column per iteration, many times more).
 */
static bool eigen_lanczos(const PhysicsWorld *world, const PhysicsBody *b, const int *order, const double *mass,
                          int band, int count, double *values, double *vectors)
{
    int n = 3 * b->nodeCount;
    int m = 3 * count + 20 < n ? 3 * count + 20 : n;

    Matrix k = {n, band, calloc((size_t)n * (size_t)(band + 1), sizeof(double))};
    double *q = malloc(sizeof(double) * (size_t)n * (size_t)(m + 1));
    double *w = malloc(sizeof(double) * (size_t)n);
    double *alpha = malloc(sizeof(double) * (size_t)m);
    double *beta = malloc(sizeof(double) * (size_t)(m + 1));
    double *t = calloc((size_t)m * (size_t)m, sizeof(double));
    double *e = malloc(sizeof(double) * (size_t)m);
    int *sorted = malloc(sizeof(int) * (size_t)m);

    bool ok = k.a && q && w && alpha && beta && t && e && sorted;

    if (ok)
    {
        assemble_stiffness(world, b, order, &k);

        double diagonal = 0.0;
        double totalMass = 0.0;

        for (int i = 0; i < n; ++i)
        {
            diagonal += k.a[(size_t)i * (size_t)(band + 1)];
            totalMass += mass[i];
        }

        double sigma = 1.0e-6 * diagonal / totalMass;

        for (int i = 0; i < n; ++i)
            k.a[(size_t)i * (size_t)(band + 1)] += sigma * mass[i];

        ok = band_cholesky(&k);

        /* q_0: deterministic pseudo-random, M-normalized. */
        unsigned int seed = 12345u;
        double norm = 0.0;

        for (int i = 0; i < n; ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            q[i] = (double)(seed >> 8) / 16777216.0 - 0.5;
            norm += q[i] * mass[i] * q[i];
        }

        for (int i = 0; i < n; ++i)
            q[i] /= sqrt(norm);

        int steps = 0;

        for (int j = 0; ok && j < m; ++j)
        {
            const double *qj = &q[(size_t)j * (size_t)n];

            for (int i = 0; i < n; ++i)
                w[i] = mass[i] * qj[i];

            band_solve(&k, w);

            /* Full reorthogonalization (twice is enough), M inner product. */
            for (int pass = 0; pass < 2; ++pass)
                for (int c = 0; c <= j; ++c)
                {
                    const double *qc = &q[(size_t)c * (size_t)n];
                    double dot = 0.0;

                    for (int i = 0; i < n; ++i)
                        dot += qc[i] * mass[i] * w[i];

                    if (pass == 0 && c == j)
                        alpha[j] = dot;
                    else if (pass == 0 && c == j - 1)
                        ;   /* beta[j] is known; the projection removes it anyway */

                    for (int i = 0; i < n; ++i)
                        w[i] -= dot * qc[i];
                }

            double b2 = 0.0;

            for (int i = 0; i < n; ++i)
                b2 += w[i] * mass[i] * w[i];

            beta[j + 1] = sqrt(b2);
            steps = j + 1;

            if (beta[j + 1] < 1.0e-14 * fabs(alpha[j]))
                break;   /* invariant subspace found */

            double *next = &q[(size_t)(j + 1) * (size_t)n];

            for (int i = 0; i < n; ++i)
                next[i] = w[i] / beta[j + 1];
        }

        if (ok)
        {
            /* Eigen-decomposition of the tridiagonal T (steps x steps). */
            int s = steps;

            for (int r = 0; r < s; ++r)
            {
                t[r * s + r] = 1.0;   /* Z starts as the identity for tqli */
                e[r] = r > 0 ? beta[r] : 0.0;
            }

            double *d = alpha;

            ok = tridiagonal_ql(d, e, s, t);

            if (ok)
            {
                /* Largest theta first = smallest lambda. */
                double *negative = malloc(sizeof(double) * (size_t)s);

                for (int r = 0; r < s; ++r)
                    negative[r] = -d[r];

                sort_ascending(negative, s, sorted);
                free(negative);

                for (int c = 0; c < count; ++c)
                {
                    if (c >= s)
                    {
                        values[c] = 1e30;

                        for (int i = 0; i < n; ++i)
                            vectors[(size_t)i * (size_t)count + (size_t)c] = 0.0;

                        continue;
                    }

                    int index = sorted[c];
                    double theta = d[index];

                    values[c] = theta > 0.0 ? 1.0 / theta - sigma : 1e30;

                    /* Ritz vector y = Q s (M-orthonormal). */
                    for (int i = 0; i < n; ++i)
                    {
                        double sum = 0.0;

                        for (int r = 0; r < s; ++r)
                            sum += q[(size_t)r * (size_t)n + (size_t)i] * t[r * s + index];

                        vectors[(size_t)i * (size_t)count + (size_t)c] = sum;
                    }
                }

                lastIterations = s;
            }
        }
    }

    free(k.a); free(q); free(w); free(alpha); free(beta); free(t); free(e); free(sorted);

    return ok;
}

/* ---------------------------------------------------------------- */
/* Analysis                                                           */
/* ---------------------------------------------------------------- */

/* Nodes ordered along the body's longest extent: narrow band. */
static int order_nodes(const PhysicsWorld *world, const PhysicsBody *b, int *order)
{
    Vec3 lower = vec3(1e30f, 1e30f, 1e30f);
    Vec3 upper = vec3(-1e30f, -1e30f, -1e30f);

    for (int i = 0; i < b->nodeCount; ++i)
    {
        Vec3 p = world->restOffset[b->firstNode + i];
        lower = vec3(fminf(lower.x, p.x), fminf(lower.y, p.y), fminf(lower.z, p.z));
        upper = vec3(fmaxf(upper.x, p.x), fmaxf(upper.y, p.y), fmaxf(upper.z, p.z));
    }

    Vec3 size = vec3_sub(upper, lower);
    int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;

    double *key = malloc(sizeof(double) * (size_t)b->nodeCount);
    int *sorted = malloc(sizeof(int) * (size_t)b->nodeCount);

    for (int i = 0; i < b->nodeCount; ++i)
    {
        Vec3 p = world->restOffset[b->firstNode + i];
        float along = axis == 0 ? p.x : axis == 1 ? p.y : p.z;
        float across1 = axis == 0 ? p.y : p.x;
        float across2 = axis == 2 ? p.y : p.z;

        /* Along the axis first, then across (small tie-break terms). */
        key[i] = (double)along + 1.0e-4 * ((double)across1 + 1.0e-4 * (double)across2);
    }

    sort_ascending(key, b->nodeCount, sorted);

    for (int rank = 0; rank < b->nodeCount; ++rank)
        order[sorted[rank]] = rank;

    free(key);
    free(sorted);

    /* Bandwidth in dofs. */
    int band = 0;

    for (int t = b->firstTet; t < b->firstTet + b->tetCount; ++t)
        for (int a = 0; a < 4; ++a)
            for (int c = 0; c < 4; ++c)
            {
                int d = order[world->tets[t][a] - b->firstNode] - order[world->tets[t][c] - b->firstNode];

                if (d < 0)
                    d = -d;

                if (3 * d + 2 > band)
                    band = 3 * d + 2;
            }

    return band;
}

typedef enum { SOLVER_AUTO, SOLVER_DENSE, SOLVER_SUBSPACE } EigenSolver;

static bool analyze(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes, EigenSolver solver)
{
    memset(modes, 0, sizeof(*modes));

    const PhysicsBody *b = &world->bodies[body];
    int n = 3 * b->nodeCount;
    int count = 6 + MODAL_MAX_MODES < n ? 6 + MODAL_MAX_MODES : n;

    int *order = malloc(sizeof(int) * (size_t)b->nodeCount);
    double *mass = malloc(sizeof(double) * (size_t)n);
    double *values = malloc(sizeof(double) * (size_t)count);
    double *vectors = malloc(sizeof(double) * (size_t)n * (size_t)count);

    bool ok = order && mass && values && vectors;

    if (ok)
    {
        int band = order_nodes(world, b, order);

        for (int i = 0; i < b->nodeCount; ++i)
            for (int axis = 0; axis < 3; ++axis)
                mass[3 * order[i] + axis] = world->mass[b->firstNode + i];

        lastIterations = 0;
        if (solver == SOLVER_DENSE || (solver == SOLVER_AUTO && n <= MODAL_DENSE_LIMIT))
            ok = eigen_dense(world, b, order, mass, count, values, vectors);
        else if (solver == SOLVER_SUBSPACE)
            ok = eigen_subspace(world, b, order, mass, band, count, values, vectors);
        else
            ok = eigen_lanczos(world, b, order, mass, band, count, values, vectors);
        modes->iterations = lastIterations;
    }

    if (ok)
    {
        modes->body = body;
        modes->nodeCount = b->nodeCount;

        /*
         * Rigid motions (3 translations, 3 rotations about the centre),
         * mass-orthonormalized. A computed mode that is mostly rigid
         * motion is a rigid mode (roundoff splits their zero eigenvalues
         * into tiny positive or negative ones) and is skipped.
         */
        double *rigid = calloc((size_t)6 * (size_t)n, sizeof(double));

        for (int i = 0; rigid != NULL && i < b->nodeCount; ++i)
        {
            Vec3 x = world->restOffset[b->firstNode + i];
            double r[6][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1},
                              {0, -x.z, x.y}, {x.z, 0, -x.x}, {-x.y, x.x, 0}};

            for (int k = 0; k < 6; ++k)
                for (int axis = 0; axis < 3; ++axis)
                    rigid[(size_t)k * (size_t)n + (size_t)(3 * order[i] + axis)] = r[k][axis];
        }

        for (int k = 0; rigid != NULL && k < 6; ++k)
        {
            double *v = &rigid[(size_t)k * (size_t)n];

            for (int j = 0; j < k; ++j)
            {
                const double *u = &rigid[(size_t)j * (size_t)n];
                double dot = 0.0;

                for (int i = 0; i < n; ++i)
                    dot += v[i] * mass[i] * u[i];

                for (int i = 0; i < n; ++i)
                    v[i] -= dot * u[i];
            }

            double norm = 0.0;

            for (int i = 0; i < n; ++i)
                norm += v[i] * mass[i] * v[i];

            norm = sqrt(norm);

            for (int i = 0; i < n; ++i)
                v[i] /= norm > 0.0 ? norm : 1.0;
        }

        for (int c = 0; c < count && modes->modeCount < MODAL_MAX_MODES; ++c)
        {
            double total = 0.0;
            double inRigid = 0.0;

            for (int i = 0; i < n; ++i)
            {
                double phi = vectors[(size_t)i * (size_t)count + (size_t)c];
                total += phi * mass[i] * phi;
            }

            for (int k = 0; rigid != NULL && k < 6; ++k)
            {
                double dot = 0.0;

                for (int i = 0; i < n; ++i)
                    dot += vectors[(size_t)i * (size_t)count + (size_t)c] * mass[i] * rigid[(size_t)k * (size_t)n + (size_t)i];

                inRigid += dot * dot;
            }

            if (values[c] <= 0.0 || inRigid > 0.5 * total)
                continue;

            double frequency = sqrt(values[c]) / (2.0 * 3.14159265358979323846);

            if (frequency > maxFrequency)
                break;

            int m = modes->modeCount++;

            modes->frequency[m] = (float)frequency;
            modes->shape[m] = malloc(sizeof(float) * (size_t)n);

            /* Back to the body's node order: shape[3 * local + axis]. */
            for (int i = 0; i < b->nodeCount; ++i)
                for (int axis = 0; axis < 3; ++axis)
                    modes->shape[m][3 * i + axis] =
                        (float)vectors[(size_t)(3 * order[i] + axis) * (size_t)count + (size_t)c];
        }

        free(rigid);
    }

    free(order); free(mass); free(values); free(vectors);

    if (!ok)
        return false;

    /* Radiation: rms normal velocity of the surface per unit modal velocity (rest frame). */
    double area = 0.0;

    for (int f = b->firstTriangle; f < b->firstTriangle + b->triangleCount; ++f)
    {
        const int *t = world->triangles[f];
        Vec3 p0 = world->restOffset[t[0]];
        Vec3 cross = vec3_cross(vec3_sub(world->restOffset[t[1]], p0), vec3_sub(world->restOffset[t[2]], p0));
        area += 0.5 * vec3_length(cross);
    }

    modes->surfaceArea = (float)area;

    for (int m = 0; m < modes->modeCount; ++m)
    {
        double sum = 0.0;

        for (int f = b->firstTriangle; f < b->firstTriangle + b->triangleCount; ++f)
        {
            const int *t = world->triangles[f];
            Vec3 p0 = world->restOffset[t[0]];
            Vec3 cross = vec3_cross(vec3_sub(world->restOffset[t[1]], p0), vec3_sub(world->restOffset[t[2]], p0));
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

bool modal_analyze(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes)
{
    return analyze(world, body, maxFrequency, modes, SOLVER_AUTO);
}

bool modal_analyze_subspace(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes)
{
    return analyze(world, body, maxFrequency, modes, SOLVER_SUBSPACE);
}

bool modal_analyze_dense(const PhysicsWorld *world, int body, float maxFrequency, BodyModes *modes)
{
    return analyze(world, body, maxFrequency, modes, SOLVER_DENSE);
}

void modal_free(BodyModes *modes)
{
    for (int m = 0; m < MODAL_MAX_MODES; ++m)
        free(modes->shape[m]);

    memset(modes, 0, sizeof(*modes));
}
