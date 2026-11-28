#include "physics/tetmesh.h"

#include <stdlib.h>
#include <string.h>

static int cells_along(float length, float cellSize)
{
    int cells = (int)ceilf(length / cellSize - 1.0e-4f);

    return cells < 1 ? 1 : cells;
}

static float signed_volume(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
{
    return vec3_dot(vec3_sub(b, a), vec3_cross(vec3_sub(c, a), vec3_sub(d, a))) / 6.0f;
}

bool tetmesh_box(Vec3 halfSize, float cellSize, TetMesh *mesh)
{
    memset(mesh, 0, sizeof(*mesh));

    int n[3] = {
        cells_along(2.0f * halfSize.x, cellSize),
        cells_along(2.0f * halfSize.y, cellSize),
        cells_along(2.0f * halfSize.z, cellSize)
    };

    int px = n[0] + 1, py = n[1] + 1, pz = n[2] + 1;

#define NODE(i, j, k) (((k) * py + (j)) * px + (i))

    mesh->nodeCount = px * py * pz;
    mesh->tetCount = 6 * n[0] * n[1] * n[2];
    mesh->triangleCount = 4 * (n[0] * n[1] + n[1] * n[2] + n[0] * n[2]);

    mesh->nodes = malloc(sizeof(Vec3) * (size_t)mesh->nodeCount);
    mesh->tets = malloc(sizeof(int[4]) * (size_t)mesh->tetCount);
    mesh->triangles = malloc(sizeof(int[3]) * (size_t)mesh->triangleCount);

    if (mesh->nodes == NULL || mesh->tets == NULL || mesh->triangles == NULL)
    {
        tetmesh_free(mesh);
        return false;
    }

    for (int k = 0; k < pz; ++k)
        for (int j = 0; j < py; ++j)
            for (int i = 0; i < px; ++i)
                mesh->nodes[NODE(i, j, k)] = vec3(
                    -halfSize.x + 2.0f * halfSize.x * (float)i / (float)n[0],
                    -halfSize.y + 2.0f * halfSize.y * (float)j / (float)n[1],
                    -halfSize.z + 2.0f * halfSize.z * (float)k / (float)n[2]);

    /*
     * Kuhn subdivision: the 6 tetrahedra of a cell follow the 6 axis
     * orders from corner (0,0,0) to corner (1,1,1).
     */
    static const int ORDERS[6][3] = {
        {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}
    };

    int t = 0;

    for (int k = 0; k < n[2]; ++k)
    {
        for (int j = 0; j < n[1]; ++j)
        {
            for (int i = 0; i < n[0]; ++i)
            {
                for (int o = 0; o < 6; ++o)
                {
                    int c[3] = {i, j, k};
                    int v[4];

                    v[0] = NODE(c[0], c[1], c[2]);

                    for (int s = 0; s < 3; ++s)
                    {
                        c[ORDERS[o][s]] += 1;
                        v[s + 1] = NODE(c[0], c[1], c[2]);
                    }

                    /* Positive orientation for every tetrahedron. */
                    if (signed_volume(mesh->nodes[v[0]], mesh->nodes[v[1]],
                                      mesh->nodes[v[2]], mesh->nodes[v[3]]) < 0.0f)
                    {
                        int swap = v[2];
                        v[2] = v[3];
                        v[3] = swap;
                    }

                    memcpy(mesh->tets[t++], v, sizeof(v));
                }
            }
        }
    }

    /*
     * Boundary: two triangles per cell face, split along the diagonal
     * from the face's lowest corner to its highest (the Kuhn diagonal),
     * wound counter-clockwise seen from outside.
     */
    int f = 0;

    for (int axis = 0; axis < 3; ++axis)
    {
        int u = (axis + 1) % 3;
        int w = (axis + 2) % 3;

        for (int side = 0; side < 2; ++side)
        {
            int fixed = side == 0 ? 0 : n[axis];

            for (int b = 0; b < n[w]; ++b)
            {
                for (int a = 0; a < n[u]; ++a)
                {
                    int corner[4][3];
                    int du[4] = {0, 1, 1, 0};
                    int dw[4] = {0, 0, 1, 1};

                    int q[4];

                    for (int m = 0; m < 4; ++m)
                    {
                        corner[m][axis] = fixed;
                        corner[m][u] = a + du[m];
                        corner[m][w] = b + dw[m];
                        q[m] = NODE(corner[m][0], corner[m][1], corner[m][2]);
                    }

                    /*
                     * (u, w, axis) is right-handed, so q0 q1 q2 is
                     * counter-clockwise seen from +axis.
                     */
                    if (side == 1)
                    {
                        int t0[3] = {q[0], q[1], q[2]};
                        int t1[3] = {q[0], q[2], q[3]};
                        memcpy(mesh->triangles[f++], t0, sizeof(t0));
                        memcpy(mesh->triangles[f++], t1, sizeof(t1));
                    }
                    else
                    {
                        int t0[3] = {q[0], q[2], q[1]};
                        int t1[3] = {q[0], q[3], q[2]};
                        memcpy(mesh->triangles[f++], t0, sizeof(t0));
                        memcpy(mesh->triangles[f++], t1, sizeof(t1));
                    }
                }
            }
        }
    }

#undef NODE

    return true;
}

void tetmesh_free(TetMesh *mesh)
{
    free(mesh->nodes);
    free(mesh->tets);
    free(mesh->triangles);

    memset(mesh, 0, sizeof(*mesh));
}
