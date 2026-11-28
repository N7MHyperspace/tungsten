#include "input.h"

#include <SDL.h>

void input_init(Input *input, InputHandler handler)
{
    input->handler = handler;
    input->running = true;
    input->pointerPressed = false;
}

void input_process(Input *input)
{
    const InputHandler *handler = &input->handler;

    SDL_Event event;

    input->pointerPressed = false;

    while (SDL_PollEvent(&event))
    {
        switch (event.type)
        {
            case SDL_QUIT:
                input->running = false;
                break;

            case SDL_MOUSEBUTTONDOWN:
                input->pointerPressed = true;

                if (event.button.button == SDL_BUTTON_LEFT &&
                    handler->pointer_down != NULL)
                {
                    handler->pointer_down(
                        handler->context,
                        (float)event.button.x,
                        (float)event.button.y
                    );
                }
                break;

            case SDL_MOUSEMOTION:
                if ((event.motion.state & SDL_BUTTON_LMASK) &&
                    handler->pointer_move != NULL)
                {
                    handler->pointer_move(
                        handler->context,
                        (float)event.motion.x,
                        (float)event.motion.y
                    );
                }
                break;

            case SDL_MOUSEBUTTONUP:
                if (event.button.button == SDL_BUTTON_LEFT &&
                    handler->pointer_up != NULL)
                {
                    handler->pointer_up(
                        handler->context,
                        (float)event.button.x,
                        (float)event.button.y
                    );
                }
                break;

            default:
                break;
        }
    }
}
