#include "renderer.h"

#include <string.h>

bool renderer_init(Renderer *renderer, int width, int height)
{
    if (renderer == NULL)
        return false;

    memset(renderer, 0, sizeof(*renderer));

    Uint32 windowFlags = SDL_WINDOW_SHOWN;

#ifndef __EMSCRIPTEN__
    /*
     * Native: the user can resize the window.
     * Browser: the application resizes the canvas to follow the page.
     */
    windowFlags |= SDL_WINDOW_RESIZABLE;
#endif

    renderer->window = SDL_CreateWindow(
        "Box2D WebAssembly",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        width,
        height,
        windowFlags
    );

    if (renderer->window == NULL)
        return false;

    /*
     * Present on vsync. Natively this keeps the loop from spinning the
     * CPU; in the browser SDL turns it into requestAnimationFrame timing
     * for the Emscripten main loop (which must already be registered).
     */
    Uint32 rendererFlags = SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC;

    renderer->renderer = SDL_CreateRenderer(
        renderer->window,
        -1,
        rendererFlags
    );

    if (renderer->renderer == NULL)
        return false;

    /*
     * A 1x1 white texture, color-modulated per rectangle.
     * A texture is needed so SDL_RenderCopyExF can rotate it.
     */

    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(
        0, 1, 1, 32, SDL_PIXELFORMAT_RGBA32
    );

    if (surface == NULL)
        return false;

    SDL_FillRect(
        surface,
        NULL,
        SDL_MapRGBA(surface->format, 255, 255, 255, 255)
    );

    renderer->rectangleTexture = SDL_CreateTextureFromSurface(
        renderer->renderer,
        surface
    );

    SDL_FreeSurface(surface);

    if (renderer->rectangleTexture == NULL)
        return false;

    SDL_SetTextureBlendMode(renderer->rectangleTexture, SDL_BLENDMODE_BLEND);

    return true;
}

void renderer_set_size(Renderer *renderer, int width, int height)
{
    if (renderer == NULL || renderer->window == NULL)
        return;

    if (width < 1) width = 1;
    if (height < 1) height = 1;

    SDL_SetWindowSize(renderer->window, width, height);
}

void renderer_get_size(const Renderer *renderer, int *width, int *height)
{
    SDL_GetWindowSize(renderer->window, width, height);
}

void renderer_begin_frame(Renderer *renderer)
{
    SDL_SetRenderDrawColor(renderer->renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer->renderer);
}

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
)
{
    SDL_FRect destination = {
        centerX - width * 0.5f,
        centerY - height * 0.5f,
        width,
        height
    };

    SDL_SetTextureColorMod(renderer->rectangleTexture, r, g, b);
    SDL_SetTextureAlphaMod(renderer->rectangleTexture, a);

    SDL_RenderCopyExF(
        renderer->renderer,
        renderer->rectangleTexture,
        NULL,
        &destination,
        angleDegrees,
        NULL,
        SDL_FLIP_NONE
    );
}

void renderer_end_frame(Renderer *renderer)
{
    SDL_RenderPresent(renderer->renderer);
}

void renderer_destroy(Renderer *renderer)
{
    if (renderer == NULL)
        return;

    if (renderer->rectangleTexture)
        SDL_DestroyTexture(renderer->rectangleTexture);

    if (renderer->renderer)
        SDL_DestroyRenderer(renderer->renderer);

    if (renderer->window)
        SDL_DestroyWindow(renderer->window);

    memset(renderer, 0, sizeof(*renderer));
}
