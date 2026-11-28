#ifndef TUNGSTEN_GL_H
#define TUNGSTEN_GL_H

/*
 * OpenGL access for both targets with one API: the OpenGL ES 3.0
 * subset, which is WebGL2 in the browser and is also part of desktop
 * OpenGL 3.3 core.
 *
 *   Browser: Emscripten provides the GLES3 functions directly.
 *   Native:  only OpenGL 1.1 is exported by the system library, so
 *            the newer functions are loaded at run time through SDL.
 *
 * Shaders are written in the common GLSL subset; gl_shader_header()
 * gives the right #version line.
 */

#include <stdbool.h>

#ifdef __EMSCRIPTEN__

#include <GLES3/gl3.h>

#else

#include <SDL_opengl.h>

/* Functions newer than OpenGL 1.1, loaded by gl_load(). */
#define TG_GL_FUNCTIONS(X)                                              \
    X(PFNGLCREATESHADERPROC,            glCreateShader)                 \
    X(PFNGLSHADERSOURCEPROC,            glShaderSource)                 \
    X(PFNGLCOMPILESHADERPROC,           glCompileShader)                \
    X(PFNGLGETSHADERIVPROC,             glGetShaderiv)                  \
    X(PFNGLGETSHADERINFOLOGPROC,        glGetShaderInfoLog)             \
    X(PFNGLDELETESHADERPROC,            glDeleteShader)                 \
    X(PFNGLCREATEPROGRAMPROC,           glCreateProgram)                \
    X(PFNGLATTACHSHADERPROC,            glAttachShader)                 \
    X(PFNGLLINKPROGRAMPROC,             glLinkProgram)                  \
    X(PFNGLGETPROGRAMIVPROC,            glGetProgramiv)                 \
    X(PFNGLGETPROGRAMINFOLOGPROC,       glGetProgramInfoLog)            \
    X(PFNGLDELETEPROGRAMPROC,           glDeleteProgram)                \
    X(PFNGLUSEPROGRAMPROC,              glUseProgram)                   \
    X(PFNGLGETUNIFORMLOCATIONPROC,      glGetUniformLocation)           \
    X(PFNGLUNIFORMMATRIX4FVPROC,        glUniformMatrix4fv)             \
    X(PFNGLUNIFORM3FVPROC,              glUniform3fv)                   \
    X(PFNGLUNIFORM1FPROC,               glUniform1f)                    \
    X(PFNGLGENBUFFERSPROC,              glGenBuffers)                   \
    X(PFNGLBINDBUFFERPROC,              glBindBuffer)                   \
    X(PFNGLBUFFERDATAPROC,              glBufferData)                   \
    X(PFNGLBUFFERSUBDATAPROC,           glBufferSubData)                \
    X(PFNGLDELETEBUFFERSPROC,           glDeleteBuffers)                \
    X(PFNGLGENVERTEXARRAYSPROC,         glGenVertexArrays)              \
    X(PFNGLBINDVERTEXARRAYPROC,         glBindVertexArray)              \
    X(PFNGLDELETEVERTEXARRAYSPROC,      glDeleteVertexArrays)           \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray)      \
    X(PFNGLVERTEXATTRIBPOINTERPROC,     glVertexAttribPointer)

#define TG_GL_DECLARE(type, name) extern type tg_##name;
TG_GL_FUNCTIONS(TG_GL_DECLARE)
#undef TG_GL_DECLARE

#define glCreateShader              tg_glCreateShader
#define glShaderSource              tg_glShaderSource
#define glCompileShader             tg_glCompileShader
#define glGetShaderiv               tg_glGetShaderiv
#define glGetShaderInfoLog          tg_glGetShaderInfoLog
#define glDeleteShader              tg_glDeleteShader
#define glCreateProgram             tg_glCreateProgram
#define glAttachShader              tg_glAttachShader
#define glLinkProgram               tg_glLinkProgram
#define glGetProgramiv              tg_glGetProgramiv
#define glGetProgramInfoLog         tg_glGetProgramInfoLog
#define glDeleteProgram             tg_glDeleteProgram
#define glUseProgram                tg_glUseProgram
#define glGetUniformLocation        tg_glGetUniformLocation
#define glUniformMatrix4fv          tg_glUniformMatrix4fv
#define glUniform3fv                tg_glUniform3fv
#define glUniform1f                 tg_glUniform1f
#define glGenBuffers                tg_glGenBuffers
#define glBindBuffer                tg_glBindBuffer
#define glBufferData                tg_glBufferData
#define glBufferSubData             tg_glBufferSubData
#define glDeleteBuffers             tg_glDeleteBuffers
#define glGenVertexArrays           tg_glGenVertexArrays
#define glBindVertexArray           tg_glBindVertexArray
#define glDeleteVertexArrays        tg_glDeleteVertexArrays
#define glEnableVertexAttribArray   tg_glEnableVertexAttribArray
#define glVertexAttribPointer       tg_glVertexAttribPointer

#endif

/* Loads the functions (native) once a context is current. */
bool gl_load(void);

/* "#version ..." line (plus precision) for the current platform. */
const char *gl_shader_header(void);

#endif
