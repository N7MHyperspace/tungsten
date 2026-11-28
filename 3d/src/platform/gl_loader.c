#include "platform/gl.h"

#ifdef __EMSCRIPTEN__

bool gl_load(void)
{
    return true;
}

const char *gl_shader_header(void)
{
    return "#version 300 es\nprecision highp float;\n";
}

#else

#include <SDL.h>

#define TG_GL_DEFINE(type, name) type tg_##name = NULL;
TG_GL_FUNCTIONS(TG_GL_DEFINE)
#undef TG_GL_DEFINE

bool gl_load(void)
{
    bool complete = true;

/*
 * SDL returns the address as void*. ISO C has no cast from object to
 * function pointers, so copy the bits (same size on every platform
 * that has OpenGL).
 */
#define TG_GL_LOAD(type, name)                                          \
    {                                                                   \
        void *address = SDL_GL_GetProcAddress(#name);                   \
        SDL_memcpy(&tg_##name, &address, sizeof(address));              \
    }                                                                   \
    if (tg_##name == NULL)                                              \
    {                                                                   \
        SDL_Log("OpenGL function missing: %s", #name);                  \
        complete = false;                                               \
    }

    TG_GL_FUNCTIONS(TG_GL_LOAD)

#undef TG_GL_LOAD

    return complete;
}

const char *gl_shader_header(void)
{
    return "#version 330 core\n";
}

#endif
