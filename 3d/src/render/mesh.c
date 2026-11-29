#include "render/mesh.h"

#include <stdlib.h>
#include <string.h>
#include <stddef.h>

#include "platform/gl.h"

void mesh_builder_init(MeshBuilder *builder)
{
    memset(builder, 0, sizeof(*builder));
}

void mesh_builder_free(MeshBuilder *builder)
{
    free(builder->vertices);
    memset(builder, 0, sizeof(*builder));
}

void mesh_builder_clear(MeshBuilder *builder)
{
    builder->count = 0;
}

static bool reserve(MeshBuilder *builder, int extra)
{
    int needed = builder->count + extra;

    if (needed <= builder->capacity)
        return true;

    int capacity = builder->capacity > 0 ? builder->capacity : 256;

    while (capacity < needed)
        capacity *= 2;

    Vertex *vertices = realloc(builder->vertices, sizeof(Vertex) * (size_t)capacity);

    if (vertices == NULL)
        return false;

    builder->vertices = vertices;
    builder->capacity = capacity;

    return true;
}

static void push(MeshBuilder *builder, Vec3 p, Vec3 n, Vec3 color, float grid)
{
    builder->vertices[builder->count++] = (Vertex){
        {p.x, p.y, p.z}, {n.x, n.y, n.z}, {color.x, color.y, color.z}, grid
    };
}

void mesh_builder_add_triangle(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c,
    Vec3 color,
    float grid
)
{
    if (!reserve(builder, 3))
        return;

    Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));

    push(builder, a, normal, color, grid);
    push(builder, b, normal, color, grid);
    push(builder, c, normal, color, grid);
}

void mesh_builder_add_triangle_colors(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c,
    Vec3 colorA, Vec3 colorB, Vec3 colorC
)
{
    if (!reserve(builder, 3))
        return;

    Vec3 normal = vec3_normalize(vec3_cross(vec3_sub(b, a), vec3_sub(c, a)));

    push(builder, a, normal, colorA, 0.0f);
    push(builder, b, normal, colorB, 0.0f);
    push(builder, c, normal, colorC, 0.0f);
}

void mesh_builder_add_quad(
    MeshBuilder *builder,
    Vec3 a, Vec3 b, Vec3 c, Vec3 d,
    Vec3 color,
    float grid
)
{
    mesh_builder_add_triangle(builder, a, b, c, color, grid);
    mesh_builder_add_triangle(builder, a, c, d, color, grid);
}

void mesh_builder_add_box(
    MeshBuilder *builder,
    Vec3 center,
    Vec3 halfSize,
    Vec3 color
)
{
    Vec3 lo = vec3_sub(center, halfSize);
    Vec3 hi = vec3_add(center, halfSize);

    Vec3 p[8] = {
        {lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {lo.x, hi.y, lo.z},
        {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}
    };

    mesh_builder_add_quad(builder, p[4], p[5], p[6], p[7], color, 0.0f); /* +z */
    mesh_builder_add_quad(builder, p[1], p[0], p[3], p[2], color, 0.0f); /* -z */
    mesh_builder_add_quad(builder, p[5], p[1], p[2], p[6], color, 0.0f); /* +x */
    mesh_builder_add_quad(builder, p[0], p[4], p[7], p[3], color, 0.0f); /* -x */
    mesh_builder_add_quad(builder, p[3], p[7], p[6], p[2], color, 0.0f); /* +y */
    mesh_builder_add_quad(builder, p[0], p[1], p[5], p[4], color, 0.0f); /* -y */
}

bool mesh_upload(Mesh *mesh, const MeshBuilder *builder)
{
    if (mesh->vertexArray == 0)
    {
        glGenVertexArrays(1, &mesh->vertexArray);
        glGenBuffers(1, &mesh->vertexBuffer);

        glBindVertexArray(mesh->vertexArray);
        glBindBuffer(GL_ARRAY_BUFFER, mesh->vertexBuffer);

        GLsizei stride = (GLsizei)sizeof(Vertex);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(Vertex, position));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(Vertex, normal));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(Vertex, color));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, stride, (const void *)offsetof(Vertex, grid));
    }
    else
    {
        glBindVertexArray(mesh->vertexArray);
        glBindBuffer(GL_ARRAY_BUFFER, mesh->vertexBuffer);
    }

    GLsizeiptr bytes = (GLsizeiptr)(sizeof(Vertex) * (size_t)builder->count);

    if (builder->count > mesh->capacity)
    {
        glBufferData(GL_ARRAY_BUFFER, bytes, builder->vertices, GL_DYNAMIC_DRAW);
        mesh->capacity = builder->count;
    }
    else if (bytes > 0)
    {
        glBufferSubData(GL_ARRAY_BUFFER, 0, bytes, builder->vertices);
    }

    mesh->vertexCount = builder->count;

    glBindVertexArray(0);

    return true;
}

void mesh_destroy(Mesh *mesh)
{
    if (mesh->vertexBuffer != 0)
        glDeleteBuffers(1, &mesh->vertexBuffer);

    if (mesh->vertexArray != 0)
        glDeleteVertexArrays(1, &mesh->vertexArray);

    memset(mesh, 0, sizeof(*mesh));
}
