#include "input/input.h"

#include <string.h>

void input_init(Input *input, SDL_Window *window, InputHandler handler)
{
    memset(input, 0, sizeof(*input));

    input->window = window;
    input->pointer = handler;
}

static void set_looking(Input *input, bool looking)
{
    input->looking = looking;

#ifndef __EMSCRIPTEN__
    /*
     * Native: hide and lock the cursor while looking. In the browser
     * the page requests pointer lock itself (it must happen inside
     * the click handler), see web/shell.html.
     */
    SDL_SetRelativeMouseMode(looking ? SDL_TRUE : SDL_FALSE);
#endif
}

void input_release(Input *input)
{
    if (input->looking)
        set_looking(input, false);

    if (input->pointerHeld && input->pointer.pointer_up != NULL)
        input->pointer.pointer_up(input->pointer.context, 0.0f, 0.0f);

    input->pointerHeld = false;
    input->heating = false;
    input->lookX = 0.0f;
    input->lookY = 0.0f;
    input->move = vec3(0.0f, 0.0f, 0.0f);
}

static void update_movement(Input *input)
{
    input->move = vec3(0.0f, 0.0f, 0.0f);

    const Uint8 *keys = SDL_GetKeyboardState(NULL);

    input->heating = !input->looking && keys[SDL_SCANCODE_H];

    if (!input->looking)
        return;

    float right = (float)keys[SDL_SCANCODE_D] - (float)keys[SDL_SCANCODE_A];
    float up = (float)keys[SDL_SCANCODE_SPACE] - (float)keys[SDL_SCANCODE_Q];
    float forward = (float)keys[SDL_SCANCODE_W] - (float)keys[SDL_SCANCODE_S];

    input->move = vec3(right, up, forward);
}

void input_process(Input *input)
{
    const InputHandler *pointer = &input->pointer;

    input->lookX = 0.0f;
    input->lookY = 0.0f;
    input->windowHidden = false;
    input->windowShown = false;

    SDL_Event event;

    while (SDL_PollEvent(&event))
    {
        switch (event.type)
        {
            case SDL_QUIT:
                input->quit = true;
                break;

            case SDL_MOUSEBUTTONDOWN:
                if (event.button.button == SDL_BUTTON_RIGHT)
                {
                    /* Looking takes over: end any drag first. */
                    if (input->pointerHeld && pointer->pointer_up != NULL)
                        pointer->pointer_up(pointer->context,
                                            (float)event.button.x,
                                            (float)event.button.y);

                    input->pointerHeld = false;
                    set_looking(input, true);
                }
                else if (event.button.button == SDL_BUTTON_LEFT && !input->looking)
                {
                    input->pointerHeld = true;

                    if (pointer->pointer_down != NULL)
                        pointer->pointer_down(pointer->context,
                                              (float)event.button.x,
                                              (float)event.button.y);
                }
                break;

            case SDL_MOUSEBUTTONUP:
                if (event.button.button == SDL_BUTTON_RIGHT)
                {
                    set_looking(input, false);
                }
                else if (event.button.button == SDL_BUTTON_LEFT && input->pointerHeld)
                {
                    input->pointerHeld = false;

                    if (pointer->pointer_up != NULL)
                        pointer->pointer_up(pointer->context,
                                            (float)event.button.x,
                                            (float)event.button.y);
                }
                break;

            case SDL_MOUSEMOTION:
                input->mouseX = (float)event.motion.x;
                input->mouseY = (float)event.motion.y;

                if (input->looking)
                {
                    input->lookX += (float)event.motion.xrel;
                    input->lookY += (float)event.motion.yrel;
                }
                else if (input->pointerHeld && pointer->pointer_move != NULL)
                {
                    pointer->pointer_move(pointer->context,
                                          (float)event.motion.x,
                                          (float)event.motion.y);
                }
                break;

            case SDL_KEYDOWN:
                if (!input->looking && !event.key.repeat && pointer->key_down != NULL)
                    pointer->key_down(pointer->context, (int)event.key.keysym.scancode);
                break;

            case SDL_WINDOWEVENT:
                switch (event.window.event)
                {
                    case SDL_WINDOWEVENT_FOCUS_LOST:
                        input_release(input);
                        break;

                    case SDL_WINDOWEVENT_MINIMIZED:
                    case SDL_WINDOWEVENT_HIDDEN:
                        input_release(input);
                        input->windowHidden = true;
                        break;

                    case SDL_WINDOWEVENT_RESTORED:
                    case SDL_WINDOWEVENT_SHOWN:
                        input->windowShown = true;
                        break;

                    default:
                        break;
                }
                break;

            default:
                break;
        }
    }

    update_movement(input);
}
