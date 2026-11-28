#ifndef TUNGSTEN_RENDERER_H
#define TUNGSTEN_RENDERER_H

#include <stdbool.h>

#include "core/math3d.h"
#include "render/mesh.h"

/*
 * Forward renderer: one lit shader (point light near the ceiling plus
 * sky/ground ambient light), a 1 m grid on surfaces that ask for it,
 * gamma-correct output.
 */

typedef struct
{
    unsigned int program;

    int viewProjectionLocation;
    int cameraPositionLocation;
    int lightPositionLocation;

    int width;
    int height;

} Renderer;

bool renderer_init(Renderer *renderer);
void renderer_destroy(Renderer *renderer);

/* Drawable size in pixels (call when the window size changes). */
void renderer_resize(Renderer *renderer, int width, int height);

void renderer_begin_frame(
    Renderer *renderer,
    Mat4 viewProjection,
    Vec3 cameraPosition,
    Vec3 lightPosition
);

void renderer_draw(Renderer *renderer, const Mesh *mesh);

#endif
