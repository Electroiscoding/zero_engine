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

// Shaders from demo_race_game.c
#define main demo_race_game_main_dummy
#include "../examples/demo_race_game.c"
#undef main

int main(void) {
    ZeroPlatformConfig cfg = {
        .title = "EXACT PBR TEST",
        .width = 1280,
        .height = 720,
        .headless = false
    };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }

    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);

    ZeroShader shader = zero_shader_create(get_race_vert_shader(), get_race_frag_shader());
    printf("Shader valid: %d\n", shader.is_valid);
    if (!shader.is_valid) return 1;

    ZeroMeshData car0_data = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    ZeroMesh car_mesh = zero_mesh_upload(&car0_data);

    ZeroMeshData wheel_data = zero_obj_parse_file("assets/models/wheel_real.obj", &arena);
    ZeroMesh wheel_mesh = zero_mesh_upload(&wheel_data);

    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(vec3(0.0f, 0.35f, 0.0f), quat_identity());

    // Chase Camera
    Mat4 proj = mat4_perspective(ZERO_DEG2RAD(62.0f), 1280.0f / 720.0f, 0.1f, 1000.0f);
    Vec3 cam_pos = vec3(0.0f, 1.8f, -5.8f);
    Vec3 cam_target = vec3(0.0f, 0.65f, 2.5f);
    Mat4 view = mat4_look_at(cam_pos, cam_target, vec3(0.0f, 1.0f, 0.0f));

    glViewport(0, 0, 1280, 720);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.15f, 0.18f, 0.22f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    zero_shader_bind(&shader);
    zero_shader_set_mat4(&shader, "u_proj", proj);
    zero_shader_set_mat4(&shader, "u_view", view);
    zero_shader_set_float(&shader, "u_is_sky", 0.0f);
    zero_shader_set_float(&shader, "u_time", 1.0f);
    zero_shader_set_vec3(&shader, "u_camera_pos", cam_pos);
    zero_shader_set_vec3(&shader, "u_light_dir", vec3_normalize(vec3(0.4f, -1.0f, 0.6f)));
    zero_shader_set_vec3(&shader, "u_light_color", vec3(1.4f, 1.35f, 1.25f));
    zero_shader_set_vec3(&shader, "u_ambient_color", vec3(0.35f, 0.40f, 0.50f));
    zero_shader_set_vec3(&shader, "u_sky_zenith", vec3(0.20f, 0.45f, 0.90f));
    zero_shader_set_vec3(&shader, "u_sky_horizon", vec3(0.65f, 0.75f, 0.90f));
    zero_shader_set_vec3(&shader, "u_ground_horizon", vec3(0.25f, 0.25f, 0.25f));
    zero_shader_set_float(&shader, "u_has_sky_hdr", 0.0f);
    zero_shader_set_float(&shader, "u_has_gantry_tex", 0.0f);
    zero_shader_set_float(&shader, "u_has_pine_tex", 0.0f);
    zero_shader_set_float(&shader, "u_has_sponsor_tex", 0.0f);

    // Car Body
    zero_shader_set_mat4(&shader, "u_model", car.transform);
    zero_shader_set_float(&shader, "u_roughness", 0.12f);
    zero_shader_set_float(&shader, "u_metallic", 0.92f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.95f, 0.08f, 0.10f)); // Apex Red
    zero_shader_set_float(&shader, "u_brake_glow", 0.0f);
    zero_shader_set_int(&shader, "u_car_damage", 0);
    zero_shader_set_float(&shader, "u_material_mode", 0.0f);
    zero_mesh_draw(&car_mesh);

    // 4 Wheels
    for (int w = 0; w < 4; ++w) {
        ZeroWheel *wh = &car.wheels[w];
        Vec3 wh_local = vec3(wh->hardpoint.x, wh->hardpoint.y - wh->current_length, wh->hardpoint.z);
        Mat4 wh_t = mat4_translate(wh_local);
        Mat4 wh_s = mat4_identity();
        Mat4 wh_side = (wh->hardpoint.x > 0.0f) ? quat_to_mat4(quat_from_axis_angle(vec3(0, 1, 0), 3.14159265f)) : mat4_identity();
        Mat4 wh_mat = mat4_mul(car.transform, mat4_mul(wh_t, mat4_mul(wh_s, wh_side)));

        zero_shader_set_mat4(&shader, "u_model", wh_mat);
        zero_shader_set_float(&shader, "u_roughness", 0.35f);
        zero_shader_set_float(&shader, "u_metallic", 0.85f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.88f, 0.90f, 0.94f));
        zero_shader_set_float(&shader, "u_brake_glow", 0.0f);
        zero_shader_set_float(&shader, "u_material_mode", 6.0f);
        zero_mesh_draw(&wheel_mesh);
    }

    uint8_t *pixels = malloc(1280 * 720 * 3);
    glReadPixels(0, 0, 1280, 720, GL_RGB, GL_UNSIGNED_BYTE, pixels);

    FILE *fp = fopen("/home/soham/.gemini/antigravity/brain/12eb58e8-337b-46c9-8343-cc85c4ce599d/exact_car_pbr.ppm", "wb");
    if (fp) {
        fprintf(fp, "P6\n1280 720\n255\n");
        for (int y = 719; y >= 0; --y) {
            fwrite(&pixels[y * 1280 * 3], 1, 1280 * 3, fp);
        }
        fclose(fp);
        printf("Saved exact_car_pbr.ppm successfully!\n");
    }

    free(pixels);
    zero_platform_shutdown(&platform);
    return 0;
}
