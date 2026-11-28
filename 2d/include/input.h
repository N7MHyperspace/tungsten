#ifndef INPUT_H
#define INPUT_H

#include <stdbool.h>

/*
 * Translates SDL events into application-level pointer events.
 *
 * The module knows nothing about the scene or physics: whoever owns
 * it supplies an InputHandler, so it can be reused unchanged.
 * Coordinates are window pixels, origin at the top-left corner.
 */
typedef struct
{
    void *context;

    void (*pointer_down)(void *context, float x, float y);
    void (*pointer_move)(void *context, float x, float y);
    void (*pointer_up)(void *context, float x, float y);

} InputHandler;

typedef struct
{
    InputHandler handler;

    /* False once the user asked to quit (window closed). */
    bool running;

    /* True when a pointer was pressed during the last poll. */
    bool pointerPressed;

} Input;

void input_init(Input *input, InputHandler handler);

/* Drains the SDL event queue and dispatches pointer events. */
void input_process(Input *input);

#endif
