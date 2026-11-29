#ifndef TUNGSTEN_INPUT_H
#define TUNGSTEN_INPUT_H

#include <stdbool.h>

#include <SDL.h>

#include "core/math3d.h"

/*
 * Mouse and keyboard.
 *
 *   Right button held  look around (mouse movement), and move:
 *                      forward/left/back/right = physical W A S D
 *                      (Z Q S D on AZERTY), up = Space, down =
 *                      physical Q (A on AZERTY).
 *   Left button        pointer events for the application (drag
 *                      springs), reported only while not looking.
 *   H (held)           heat gun on the surface under the cursor.
 *   Other keys         reported to the application while not looking.
 *
 * Keys are read by physical position (scancodes), so the layout of
 * the keyboard does not matter.
 */

typedef struct
{
    void *context;

    void (*pointer_down)(void *context, float x, float y);
    void (*pointer_move)(void *context, float x, float y);
    void (*pointer_up)(void *context, float x, float y);

    /* A key was pressed (SDL scancode); not called while looking. */
    void (*key_down)(void *context, int scancode);

} InputHandler;

typedef struct
{
    SDL_Window *window;
    InputHandler pointer;

    bool quit;              /* the window was closed                  */
    bool looking;           /* right button held                      */
    bool pointerHeld;       /* left button held (drag in progress)    */

    float lookX;            /* mouse movement this frame, pixels      */
    float lookY;

    float mouseX;           /* cursor position, window pixels         */
    float mouseY;

    bool heating;           /* heat key (physical H) held, not looking */

    Vec3 move;              /* x right, y up, z forward, -1..1        */

    bool windowHidden;      /* minimized or hidden (native)           */
    bool windowShown;       /* restored (native)                      */

} Input;

void input_init(Input *input, SDL_Window *window, InputHandler handler);

/* Drains the SDL event queue and updates the state for this frame. */
void input_process(Input *input);

/*
 * Releases everything held (looking, dragging, keys): call when focus
 * or visibility is lost so nothing stays stuck.
 */
void input_release(Input *input);

#endif
