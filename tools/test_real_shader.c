#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "zero_core.h"
#include "zero_memory.h"
#include "zero_math.h"
#include "zero_gl_defs.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"
#include "zero_mesh.h"
#include "zero_image.h"
#include "zero_camera.h"
#include "zero_obj.h"
#include "zero_vehicle_physics.h"
#include "zero_race_camera.h"

extern void glClearColor(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
extern void glClear(GLbitfield mask);
extern void glEnable(GLenum cap);
extern void glDisable(GLenum cap);
extern void glViewport(GLint x, GLint y, GLsizei w, GLsizei h);
extern GLenum glGetError(void);
extern void glReadPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void *pixels);

// Shaders from demo_race_game.c:
extern const char *get_race_vert_shader(void);
extern const char *get_race_frag_shader(void);

// Let's copy shader functions directly
static const char *vert_src =
        "#version 330 core\n"
        "layout(location = 0) in vec3 a_pos;\n"
        "layout(location = 1) in vec3 a_normal;\n"
        "layout(location = 2) in vec2 a_uv;\n"
        "uniform mat4 u_model;\n"
        "uniform mat4 u_view;\n"
        "uniform mat4 u_proj;\n"
        "uniform float u_is_sky;\n"
        "uniform float u_time;\n"
        "uniform float u_material_mode;\n"
        "out vec3 v_normal;\n"
        "out vec3 v_world_pos;\n"
        "out vec3 v_local_pos;\n"
        "out vec2 v_uv;\n"
        "out vec3 v_sky_ray;\n"
        "void main() {\n"
        "    v_local_pos = a_pos;\n"
        "    if (u_is_sky > 0.5) {\n"
        "        v_uv = a_uv;\n"
        "        v_world_pos = a_pos;\n"
        "        v_normal = -normalize(a_pos);\n"
        "        v_sky_ray = normalize(a_pos);\n"
        "        mat4 rot_view = mat4(mat3(u_view));\n"
        "        gl_Position = (u_proj * rot_view * vec4(a_pos, 1.0)).xyww;\n"
        "    } else {\n"
        "        vec4 world_pos = u_model * vec4(a_pos, 1.0);\n"
        "        v_world_pos = world_pos.xyz;\n"
        "        v_normal = mat3(u_model) * a_normal;\n"
        "        v_uv = a_uv;\n"
        "        gl_Position = u_proj * u_view * world_pos;\n"
        "    }\n"
        "}\n";

