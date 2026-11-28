#include "render/renderer.h"

#include <SDL.h>
#include <string.h>

#include "platform/gl.h"

static const char *VERTEX_SHADER =
    "layout(location = 0) in vec3 aPosition;\n"
    "layout(location = 1) in vec3 aNormal;\n"
    "layout(location = 2) in vec3 aColor;\n"
    "layout(location = 3) in float aGrid;\n"
    "uniform mat4 uViewProjection;\n"
    "out vec3 vPosition;\n"
    "out vec3 vNormal;\n"
    "out vec3 vColor;\n"
    "out float vGrid;\n"
    "void main()\n"
    "{\n"
    "    vPosition = aPosition;\n"
    "    vNormal = aNormal;\n"
    "    vColor = aColor;\n"
    "    vGrid = aGrid;\n"
    "    gl_Position = uViewProjection * vec4(aPosition, 1.0);\n"
    "}\n";

static const char *FRAGMENT_SHADER =
    "in vec3 vPosition;\n"
    "in vec3 vNormal;\n"
    "in vec3 vColor;\n"
    "in float vGrid;\n"
    "uniform vec3 uCameraPosition;\n"
    "uniform vec3 uLightPosition;\n"
    "out vec4 fragColor;\n"
    "void main()\n"
    "{\n"
    "    vec3 n = normalize(vNormal);\n"
    /* 1 m grid lines, antialiased with screen-space derivatives. */
    "    vec2 uv = abs(n.y) > 0.5 ? vPosition.xz\n"
    "            : (abs(n.x) > 0.5 ? vPosition.zy : vPosition.xy);\n"
    "    vec2 cell = abs(fract(uv - 0.5) - 0.5) / fwidth(uv);\n"
    "    float line = 1.0 - min(min(cell.x, cell.y), 1.0);\n"
    "    vec3 albedo = mix(vColor, vColor * 0.6, line * vGrid);\n"
    /* Point light with inverse-square falloff, sky/ground ambient. */
    "    vec3 toLight = uLightPosition - vPosition;\n"
    "    float distance2 = dot(toLight, toLight);\n"
    "    vec3 l = toLight * inversesqrt(distance2);\n"
    "    float diffuse = max(dot(n, l), 0.0) * 18.0 / (1.0 + distance2);\n"
    "    float ambient = mix(0.10, 0.22, 0.5 + 0.5 * n.y);\n"
    /* Small specular highlight. */
    "    vec3 v = normalize(uCameraPosition - vPosition);\n"
    "    float specular = pow(max(dot(n, normalize(l + v)), 0.0), 32.0) * 0.15 * diffuse;\n"
    "    vec3 color = albedo * (ambient + diffuse) + vec3(specular);\n"
    "    fragColor = vec4(pow(color, vec3(1.0 / 2.2)), 1.0);\n"
    "}\n";

static unsigned int compile(GLenum type, const char *body)
{
    const char *sources[2] = {gl_shader_header(), body};

    GLuint shader = glCreateShader(type);

    glShaderSource(shader, 2, sources, NULL);
    glCompileShader(shader);

    GLint ok = 0;

    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);

    if (!ok)
    {
        char log[1024];

        glGetShaderInfoLog(shader, sizeof(log), NULL, log);
        SDL_Log("Shader compilation failed: %s", log);
        glDeleteShader(shader);

        return 0;
    }

    return shader;
}

bool renderer_init(Renderer *renderer)
{
    memset(renderer, 0, sizeof(*renderer));

    GLuint vertex = compile(GL_VERTEX_SHADER, VERTEX_SHADER);
    GLuint fragment = compile(GL_FRAGMENT_SHADER, FRAGMENT_SHADER);

    if (vertex == 0 || fragment == 0)
        return false;

    GLuint program = glCreateProgram();

    glAttachShader(program, vertex);
    glAttachShader(program, fragment);
    glLinkProgram(program);

    glDeleteShader(vertex);
    glDeleteShader(fragment);

    GLint ok = 0;

    glGetProgramiv(program, GL_LINK_STATUS, &ok);

    if (!ok)
    {
        char log[1024];

        glGetProgramInfoLog(program, sizeof(log), NULL, log);
        SDL_Log("Shader link failed: %s", log);
        glDeleteProgram(program);

        return false;
    }

    renderer->program = program;
    renderer->viewProjectionLocation = glGetUniformLocation(program, "uViewProjection");
    renderer->cameraPositionLocation = glGetUniformLocation(program, "uCameraPosition");
    renderer->lightPositionLocation = glGetUniformLocation(program, "uLightPosition");

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    return true;
}

void renderer_destroy(Renderer *renderer)
{
    if (renderer->program != 0)
        glDeleteProgram(renderer->program);

    memset(renderer, 0, sizeof(*renderer));
}

void renderer_resize(Renderer *renderer, int width, int height)
{
    renderer->width = width > 0 ? width : 1;
    renderer->height = height > 0 ? height : 1;

    glViewport(0, 0, renderer->width, renderer->height);
}

void renderer_begin_frame(
    Renderer *renderer,
    Mat4 viewProjection,
    Vec3 cameraPosition,
    Vec3 lightPosition
)
{
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glUseProgram(renderer->program);

    glUniformMatrix4fv(renderer->viewProjectionLocation, 1, GL_FALSE, viewProjection.m);
    glUniform3fv(renderer->cameraPositionLocation, 1, &cameraPosition.x);
    glUniform3fv(renderer->lightPositionLocation, 1, &lightPosition.x);
}

void renderer_draw(Renderer *renderer, const Mesh *mesh)
{
    (void)renderer;

    if (mesh->vertexCount == 0)
        return;

    glBindVertexArray(mesh->vertexArray);
    glDrawArrays(GL_TRIANGLES, 0, mesh->vertexCount);
    glBindVertexArray(0);
}
