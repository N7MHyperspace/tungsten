#ifndef RENDERER_H
#define RENDERER_H

#include <SDL.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    SDL_Window *window;
    SDL_Renderer *renderer;
    SDL_Texture *rectangleTexture;

} Renderer;

bool renderer_init(Renderer *renderer, int width, int height);
void renderer_destroy(Renderer *renderer);

void renderer_set_size(Renderer *renderer, int width, int height);
void renderer_get_size(const Renderer *renderer, int *width, int *height);

/* Clears the screen to black. */
void renderer_begin_frame(Renderer *renderer);

/*
 * Draws a filled rectangle in screen pixels.
 * (centerX, centerY): centre, angleDegrees: clockwise on screen.
 */
void renderer_draw_rectangle(
    Renderer *renderer,
    float centerX,
    float centerY,
    float width,
    float height,
    double angleDegrees,
    uint8_t r,
    uint8_t g,
    uint8_t b,
    uint8_t a
);

void renderer_end_frame(Renderer *renderer);

#endif
