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

// Forward declare external GL functions
extern void glClearColor(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
extern void glClear(GLbitfield mask);
extern void glEnable(GLenum cap);
extern void glDisable(GLenum cap);
extern void glViewport(GLint x, GLint y, GLsizei w, GLsizei h);
extern GLenum glGetError(void);
extern void glReadPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void *pixels);

static const char *vert_src =
    "#version 330 core\n"
    "layout(location = 0) in vec3 a_pos;\n"
    "layout(location = 1) in vec3 a_normal;\n"
    "layout(location = 2) in vec2 a_uv;\n"
    "uniform mat4 u_model;\n"
    "uniform mat4 u_view;\n"
    "uniform mat4 u_proj;\n"
    "out vec3 v_normal;\n"
    "out vec2 v_uv;\n"
    "void main() {\n"
    "    v_normal = mat3(u_model) * a_normal;\n"
    "    v_uv = a_uv;\n"
    "    gl_Position = u_proj * u_view * u_model * vec4(a_pos, 1.0);\n"
    "}\n";

static const char *frag_src =
    "#version 330 core\n"
    "in vec3 v_normal;\n"
    "in vec2 v_uv;\n"
    "uniform vec3 u_object_color;\n"
    "uniform float u_material_mode;\n"
    "out vec4 frag_color;\n"
    "void main() {\n"
    "    vec3 N = normalize(v_normal);\n"
    "    vec3 L = normalize(vec3(0.5, 1.0, 0.3));\n"
    "    float diff = max(dot(N, L), 0.2);\n"
    "    vec3 col = u_object_color * diff;\n"
    "    frag_color = vec4(col, 1.0);\n"
    "}\n";

int main(void) {
    ZeroPlatformConfig cfg = {
        .title = "TEST FRAME",
        .width = 1280,
        .height = 720,
        .headless = false
    };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }
    printf("Platform init OK, is_headless: %d\n", platform.headless);

    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);

    ZeroShader shader = zero_shader_create(vert_src, frag_src);
    printf("Shader valid: %d (program=%u)\n", shader.is_valid, shader.program_id);

    ZeroMeshData car0_data = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    printf("car0_data: %u verts\n", car0_data.vertex_count);
    ZeroMesh car_mesh = zero_mesh_upload(&car0_data);
    printf("car_mesh valid: %d, vao=%u, vbo=%u, ebo=%u, err=0x%x\n",
           car_mesh.is_valid, car_mesh.vao, car_mesh.vbo, car_mesh.ebo, glGetError());

    ZeroMeshData wheel_data = zero_obj_parse_file("assets/models/wheel_real.obj", &arena);
    ZeroMesh wheel_mesh = zero_mesh_upload(&wheel_data);
    printf("wheel_mesh valid: %d, vao=%u, err=0x%x\n", wheel_mesh.is_valid, wheel_mesh.vao, glGetError());

    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(vec3(0.0f, 0.35f, 0.0f), quat_identity());

    // Setup camera
    Mat4 proj = mat4_perspective(ZERO_DEG2RAD(60.0f), 1280.0f / 720.0f, 0.1f, 1000.0f);
    Vec3 cam_pos = vec3(0.0f, 1.8f, -5.8f);
    Vec3 cam_target = vec3(0.0f, 0.65f, 2.5f);
    Mat4 view = mat4_look_at(cam_pos, cam_target, vec3(0.0f, 1.0f, 0.0f));

    glViewport(0, 0, 1280, 720);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.2f, 0.3f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    zero_shader_bind(&shader);
    zero_shader_set_mat4(&shader, "u_proj", proj);
    zero_shader_set_mat4(&shader, "u_view", view);

    // Draw car
    zero_shader_set_mat4(&shader, "u_model", car.transform);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.95f, 0.08f, 0.10f));
    zero_mesh_draw(&car_mesh);

    // Draw wheels
    for (int w = 0; w < 4; ++w) {
        ZeroWheel *wh = &car.wheels[w];
        Vec3 wh_local = vec3(wh->hardpoint.x, wh->hardpoint.y - wh->current_length, wh->hardpoint.z);
        Mat4 wh_t = mat4_translate(wh_local);
        Mat4 wh_mat = mat4_mul(car.transform, wh_t);
        zero_shader_set_mat4(&shader, "u_model", wh_mat);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.8f, 0.8f, 0.8f));
        zero_mesh_draw(&wheel_mesh);
    }

    GLenum render_err = glGetError();
    printf("Render GL error: 0x%x\n", render_err);

    // Read pixels and save PPM
    uint8_t *pixels = malloc(1280 * 720 * 3);
    // glPixelStorei
    glReadPixels(0, 0, 1280, 720, GL_RGB, GL_UNSIGNED_BYTE, pixels);

    FILE *fp = fopen("/home/soham/.gemini/antigravity/brain/a8cd4e62-196b-4e5e-9f0f-181a08fcd819/scratch/test_render.ppm", "wb");
    if (fp) {
        fprintf(fp, "P6\n1280 720\n255\n");
        // Flip vertically
        for (int y = 719; y >= 0; --y) {
            fwrite(&pixels[y * 1280 * 3], 1, 1280 * 3, fp);
        }
        fclose(fp);
        printf("Saved test_render.ppm successfully!\n");
    }

    free(pixels);
    zero_platform_shutdown(&platform);
    return 0;
}
