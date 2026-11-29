#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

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
#include "zero_race_ui.h"
#include "zero_track_mesh.h"
#include "zero_track_spline.h"
#include "zero_postprocess.h"

#define main demo_race_game_dummy_main
#include "../examples/demo_race_game.c"
#undef main

static bool save_ppm(const char *path, uint8_t *pixels, int w, int h) {
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        perror("save_ppm fopen failed");
        return false;
    }
    fprintf(fp, "P6\n%d %d\n255\n", w, h);
    for (int y = h - 1; y >= 0; --y) {
        fwrite(&pixels[y * w * 3], 1, w * 3, fp);
    }
    fclose(fp);
    return true;
}

int main(int argc, char **argv) {
    int target_frame = 1;
    if (argc > 1) target_frame = atoi(argv[1]);

    ZeroPlatformConfig cfg = {
        .title = "OFFLINE 3D DIAGNOSTIC",
        .width = 1280,
        .height = 720,
        .headless = false
    };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }
    zero_gl_load_core_profile();

    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);

    // 1. Shaders & Post-Processing
    ZeroShader shader = zero_shader_create(get_race_vert_shader(), get_race_frag_shader());
    if (!shader.is_valid) {
        printf("ERROR: Main race shader failed to compile!\n");
        return 1;
    }
    ZeroHDRPipeline hdr_pp;
    zero_postprocess_init(&hdr_pp, 1280, 720);

    ZeroMesh sky_sphere = create_unit_sphere();
    ZeroMesh shadow_quad = create_shadow_quad();
    ZeroMesh grandstands_mesh = create_grandstands_mesh();
    ZeroMesh distance_markers_mesh = create_distance_markers_mesh();

    // 2. Load Textures
    ZeroImage sky_img = zero_image_load_tga_file("assets/textures/sky/golden_gate_sky.tga", &arena);
    if (!sky_img.is_valid) sky_img = zero_image_load_tga_file("assets/textures/sky_hdr.tga", &arena);
    GLuint sky_tex = zero_image_upload_texture(&sky_img);

    ZeroImage gantry_img = zero_image_load_tga_file("assets/textures/gantry_real.tga", &arena);
    GLuint gantry_tex = zero_image_upload_texture(&gantry_img);

    ZeroImage pine_leaves_img = zero_image_load_tga_file("assets/textures/pine_leaves.tga", &arena);
    GLuint pine_leaves_tex = zero_image_upload_texture(&pine_leaves_img);

    ZeroImage pine_bark_img = zero_image_load_tga_file("assets/textures/pine_bark.tga", &arena);
    GLuint pine_bark_tex = zero_image_upload_texture(&pine_bark_img);

    ZeroImage sponsor_img = zero_image_load_tga_file("assets/textures/sponsors/sponsor_strip.tga", &arena);
    GLuint sponsor_tex = zero_image_upload_texture(&sponsor_img);

    ZeroImage asphalt_albedo_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_albedo.tga", &arena);
    GLuint asphalt_albedo_tex = zero_image_upload_texture(&asphalt_albedo_img);

    ZeroImage asphalt_normal_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_normal.tga", &arena);
    GLuint asphalt_normal_tex = zero_image_upload_texture(&asphalt_normal_img);

    ZeroImage asphalt_roughness_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_roughness.tga", &arena);
    GLuint asphalt_roughness_tex = zero_image_upload_texture(&asphalt_roughness_img);

    // 3. Load Real Geometry
    ZeroMeshData car0_data = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    ZeroMesh car_mesh = (car0_data.vertex_count > 0) ? zero_mesh_upload(&car0_data) : create_shadow_quad();

    ZeroMeshData wheel_data = zero_obj_parse_file("assets/models/wheel_real.obj", &arena);
    ZeroMesh wheel_mesh = (wheel_data.vertex_count > 0) ? zero_mesh_upload(&wheel_data) : create_shadow_quad();

    ZeroMeshData gantry_data = zero_obj_parse_file("assets/models/gantry_real.obj", &arena);
    ZeroMesh gantry_mesh = (gantry_data.vertex_count > 0) ? zero_mesh_upload(&gantry_data) : create_shadow_quad();

    ZeroMeshData forest_leaves_data = zero_obj_parse_file("assets/models/forest_leaves_real.obj", &arena);
    ZeroMesh forest_leaves_mesh = (forest_leaves_data.vertex_count > 0) ? zero_mesh_upload(&forest_leaves_data) : create_shadow_quad();

    ZeroMeshData forest_trunk_data = zero_obj_parse_file("assets/models/forest_trunk_real.obj", &arena);
    ZeroMesh forest_trunk_mesh = (forest_trunk_data.vertex_count > 0) ? zero_mesh_upload(&forest_trunk_data) : create_shadow_quad();

    ZeroTrackMeshes track_mesh = zero_track_meshes_generate_spline(zero_track_get_spline(0), ZERO_TRACK_SPLINE_COUNT, &arena);
    ZeroMesh sponsor_boards_mesh = create_sponsor_boards_mesh(zero_track_get_spline(0));

    // Particle system
    ZeroParticleSystem ps;
    particle_system_init(&ps);

    // UI
    ZeroGameUI gui;
    zero_game_ui_init(&gui);
    gui.state = ZERO_STATE_RACING;

    ZeroGameTelemetry telem;
    memset(&telem, 0, sizeof(telem));
    telem.total_laps = 3;
    telem.current_lap = 1;
    telem.race_position = 1;
    telem.ai_teach_laps = 13;

    // Vehicle Setup on Track 0 straightaway
    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(vec3(125.0f, 0.35f, 0.0f), quat_identity());
    TrackEnvironment env = get_track_env(0);
    ZeroPostProcessConfig pp_cfg = {
        .exposure = env.exposure,
        .bloom_intensity = env.bloom_intensity,
        .bloom_threshold = env.bloom_threshold,
        .vignette_strength = 0.45f,
        .chromatic_aberration = 0.18f,
        .speed_streaks = 0.0f
    };

    if (target_frame == 1) {
        // Frame 1: Cruising under gantry
        car.position = vec3(125.0f, 0.35f, 1.8f);
        car.velocity = vec3(0.0f, 0.0f, 10.28f); // 23 mph
        car.speed_kmh = 37.0f;
        car.engine_rpm = 2300.0f;
        telem.speed_kmh = 37.0f;
        telem.engine_rpm = 2300.0f;
        telem.gear = 2;
        telem.current_lap_time = 0.023f;
        telem.nitro_meter = 0.85f;

        // Subtle blue-gray tire friction smoke wisps at rear contact patches (Frame 1 reference)
        for (int p = 0; p < 14; ++p) {
            float side = (p % 2 == 0) ? -0.88f : 0.88f;
            float off_x = side + ((float)(p % 3) - 1.0f) * 0.04f;
            float off_z = -1.35f - ((float)p / 14.0f) * 0.35f;
            Vec3 smk_p = vec3_add(car.position, vec3(off_x, 0.06f, off_z));
            Vec3 smk_v = vec3(side * 0.12f, 0.08f, -0.4f);
            particle_spawn_ext(&ps, smk_p, smk_v, vec4(0.72f, 0.76f, 0.82f, 0.18f), 0.18f, 1.0f, false, 0.94f);
        }
    } else if (target_frame == 2) {
        // Frame 2: Cornering Drift
        car.position = vec3(125.0f, 0.35f, 1.8f);
        car.orientation = quat_from_axis_angle(vec3(0, 1, 0), -0.28f);
        car.velocity = vec3(-4.0f, 0.0f, 36.0f); // 82 mph
        car.speed_kmh = 132.0f;
        car.engine_rpm = 5800.0f;
        car.is_drifting = true;
        car.drift_angle = 180.0f;
        car.drift_score = 812.0f;
        car.visual_steer_angle = 0.38f; // Counter-steer
        car.chassis_roll = 0.09f;        // Body roll
        telem.speed_kmh = 132.0f;
        telem.engine_rpm = 5800.0f;
        telem.gear = 3;
        telem.current_lap_time = 8.520f;
        telem.is_drifting = true;
        telem.drift_angle = 180.0f;
        telem.drift_score = 812.0f;
        telem.nitro_meter = 0.85f;

        // Spawn voluminous billowing tire smoke clouds matching Reference Frame 2
        for (int p = 0; p < 130; ++p) {
            float side = (p % 2 == 0) ? -1.0f : 1.0f;
            float t = (float)(p / 2) / 65.0f;
            float off_x = side * (0.95f + t * 1.55f) + ((float)(p % 5) - 2.0f) * 0.10f;
            float off_z = -1.15f - t * 2.8f;
            float off_y = 0.08f + t * 0.65f + ((float)(p % 3)) * 0.04f;
            Vec3 smk_p = vec3_add(car.position, vec3(off_x, off_y, off_z));
            Vec3 smk_v = vec3(side * 0.75f, 0.25f, -0.9f);
            float sz = 0.35f + t * 0.52f + (float)(p % 3) * 0.05f;
            particle_spawn_ext(&ps, smk_p, smk_v, vec4(0.76f, 0.78f, 0.80f, 0.30f), sz, 1.8f, false, 0.92f);
        }
    } else if (target_frame == 3) {
        // Frame 3: Boosting at 156 MPH
        car.position = vec3(125.0f, 0.35f, 1.8f);
        car.velocity = vec3(0.0f, 0.0f, 69.7f); // 156 mph
        car.speed_kmh = 251.0f;
        car.engine_rpm = 7400.0f;
        car.is_boosting = true;
        telem.speed_kmh = 251.0f;
        telem.engine_rpm = 7400.0f;
        telem.gear = 5;
        telem.current_lap_time = 10.840f;
        telem.is_boosting = false;
        telem.nitro_meter = 0.95f;
        pp_cfg.speed_streaks = 0.0f;

        // Spawn twin distinct 3D supersonic exhaust flame jets & road lighting
        for (int p = 0; p < 32; ++p) {
            float side = (p % 2 == 0) ? -0.42f : 0.42f;
            float t = (float)(p / 2) / 16.0f;
            float off_z = -1.78f - t * 0.75f;
            float spread = (1.0f + t * 1.2f);
            float off_x = side + ((float)(p % 3) - 1.0f) * 0.005f * spread;
            float off_y = 0.22f + ((float)(p % 3) - 1.0f) * 0.004f * spread;
            Vec3 flm_p = vec3_add(car.position, vec3(off_x, off_y, off_z));
            Vec4 flm_col = (t < 0.25f) ? vec4(1.2f, 3.8f, 8.5f, 0.98f) :
                           (t < 0.70f) ? vec4(4.2f, 1.8f, 0.25f, 0.90f) :
                                         vec4(1.8f, 0.6f, 0.08f, 0.65f);
            float sz = 0.09f + t * 0.09f;
            particle_spawn_ext(&ps, flm_p, vec3(0, 0, -18.0f), flm_col, sz, 0.25f, false, 0.98f);
        }
        // High-speed aerodynamic tire wake & road dust trails streaming at 156 MPH
        for (int p = 0; p < 70; ++p) {
            float side = (p % 2 == 0) ? -0.92f : 0.92f;
            float t = (float)(p / 2) / 35.0f;
            float off_x = side * (1.0f + t * 0.65f) + ((float)(p % 3) - 1.0f) * 0.06f;
            float off_z = -1.35f - t * 3.8f;
            float off_y = 0.08f + t * 0.45f;
            Vec3 smk_p = vec3_add(car.position, vec3(off_x, off_y, off_z));
            particle_spawn_ext(&ps, smk_p, vec3(side * 0.5f, 0.18f, -4.5f), vec4(0.74f, 0.76f, 0.78f, 0.26f), 0.28f + t * 0.45f, 1.6f, false, 0.92f);
        }
    } else if (target_frame == 4) {
        // Frame 4: Ramp Landing Bottom-Out
        car.position = vec3(125.0f, 0.20f, 1.8f); // Slammed down
        car.orientation = quat_from_axis_angle(vec3(0, 1, 0), 0.11f); // Subtle landing yaw
        car.chassis_roll = -0.05f;
        car.visual_steer_angle = -0.16f; // Front wheels turned into landing
        car.velocity = vec3(0.0f, -0.5f, 61.2f); // 137 mph
        car.speed_kmh = 220.0f;
        car.engine_rpm = 6800.0f;
        car.suspension_heave = -0.14f; // Bottomed out
        telem.speed_kmh = 220.0f;
        telem.engine_rpm = 6800.0f;
        telem.gear = 4;
        telem.current_lap_time = 12.820f;
        telem.jump_landing_timer = 2.0f;
        telem.nitro_meter = 0.85f;
        pp_cfg.god_rays_intensity = 0.95f;
        pp_cfg.sun_screen_pos = vec2(0.12f, 0.95f);

        // Spawn explosive needle sparks spraying backwards and laterally across tarmac
        for (int p = 0; p < 180; ++p) {
            float side = (p % 2 == 0) ? -1.0f : 1.0f;
            float spread = ((float)(p / 2) / 90.0f); // 0.0 to 1.0
            float age = 0.005f + ((float)p / 180.0f) * 0.065f;
            float vx = side * (4.0f + spread * 28.0f);
            float vz = -11.0f - (1.0f - spread) * 28.0f - (float)(p % 7) * 2.0f;
            float vy = 0.04f + ((float)(p % 5) / 5.0f) * 0.12f;
            Vec3 spk_v = vec3(vx, vy, vz);
            float start_x = side * (0.06f + ((float)(p % 7) / 7.0f) * 0.35f);
            float start_z = 0.25f - ((float)(p % 9) / 9.0f) * 0.7f;
            Vec3 origin = vec3(car.position.x + start_x, 0.035f, car.position.z + start_z);
            Vec3 spk_p = vec3_add(origin, vec3_scale(spk_v, age));
            spk_p.y = fmaxf(0.025f, spk_p.y);
            Vec4 spk_col = vec4(18.0f, 12.0f, 3.5f, 1.0f);
            particle_spawn_ext(&ps, spk_p, spk_v, spk_col, 0.12f, 0.35f, true, 0.96f);
        }
        // Landing tire scrub dust puffs
        for (int p = 0; p < 45; ++p) {
            float side = (p % 2 == 0) ? -1.0f : 1.0f;
            float t = (float)p / 45.0f;
            Vec3 dst_p = vec3(car.position.x + side * (0.95f + t * 0.4f), 0.06f + t * 0.25f, car.position.z - 1.2f - t * 1.5f);
            particle_spawn_ext(&ps, dst_p, vec3(side * 0.5f, 0.15f, -1.8f), vec4(0.74f, 0.76f, 0.78f, 0.25f), 0.30f + t * 0.35f, 1.4f, false, 0.90f);
        }
        for (int p = 0; p < 30; ++p) {
            float side = (p % 2 == 0) ? -1.0f : 1.0f;
            Vec3 emb_p = vec3(car.position.x + side * (0.3f + (float)(p % 5) * 0.12f), 0.025f, car.position.z - 0.8f - (float)p * 0.05f);
            Vec3 emb_v = vec3(side * (2.0f + (float)(p % 3)), 0.08f, -4.0f - (float)(p % 4) * 2.0f);
            particle_spawn_ext(&ps, emb_p, emb_v, vec4(8.0f, 4.0f, 1.0f, 1.0f), 0.06f, 0.6f, true, 0.95f);
        }
        // Twin cyan backfire pops at exhaust tips (Frame 4 reference)
        Vec3 exh_l = vec3_add(car.position, vec3(-0.42f, 0.24f, -1.82f));
        Vec3 exh_r = vec3_add(car.position, vec3( 0.42f, 0.24f, -1.82f));
        for (int b = 0; b < 3; ++b) {
            float b_off = (float)b * 0.03f;
            particle_spawn_ext(&ps, vec3_add(exh_l, vec3(0, 0, -b_off)), vec3(0, 0, -4.0f), vec4(0.4f, 1.8f, 3.2f, 0.95f), 0.12f + b * 0.03f, 0.20f, false, 0.90f);
            particle_spawn_ext(&ps, vec3_add(exh_r, vec3(0, 0, -b_off)), vec3(0, 0, -4.0f), vec4(0.4f, 1.8f, 3.2f, 0.95f), 0.12f + b * 0.03f, 0.20f, false, 0.90f);
        }
    }

    // Camera positioning along track
    Mat4 car_rot = quat_to_mat4(car.orientation);
    Vec3 car_fwd = vec3(car_rot.m[8], car_rot.m[9], car_rot.m[10]);
    Vec3 track_cam_fwd = (target_frame == 2) ? vec3(0.0f, 0.0f, 1.0f) : car_fwd;
    Vec3 cam_pos = vec3_sub(car.position, vec3_scale(track_cam_fwd, 5.6f));
    cam_pos.y += 1.65f;
    Vec3 cam_target = vec3_add(car.position, vec3(0.0f, 0.80f, 2.2f));
    Mat4 view = mat4_look_at(cam_pos, cam_target, vec3(0.0f, 1.0f, 0.0f));
    Mat4 proj = mat4_perspective(ZERO_DEG2RAD(62.0f), 1280.0f / 720.0f, 0.1f, 1000.0f);

    // HDR Scene Pass
    zero_postprocess_begin(&hdr_pp);

    zero_shader_bind(&shader);
    zero_shader_set_mat4(&shader, "u_view", view);
    zero_shader_set_mat4(&shader, "u_proj", proj);
    zero_shader_set_vec3(&shader, "u_camera_pos", cam_pos);
    zero_shader_set_vec3(&shader, "u_light_dir", env.light_dir);
    zero_shader_set_vec3(&shader, "u_light_color", env.light_color);
    zero_shader_set_vec3(&shader, "u_ambient_color", env.ambient_color);
    zero_shader_set_vec3(&shader, "u_sky_zenith", env.sky_zenith);
    zero_shader_set_vec3(&shader, "u_sky_horizon", env.sky_horizon);
    zero_shader_set_vec3(&shader, "u_ground_horizon", env.ground_horizon);
    zero_shader_set_float(&shader, "u_time", 1.0f);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, sky_tex);
    zero_shader_set_int(&shader, "u_sky_hdr", 3);
    zero_shader_set_float(&shader, "u_has_sky_hdr", sky_img.is_valid ? 1.0f : 0.0f);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE4);
    glBindTexture(GL_TEXTURE_2D, gantry_tex);
    zero_shader_set_int(&shader, "u_gantry_tex", 4);
    zero_shader_set_float(&shader, "u_has_gantry_tex", gantry_img.is_valid ? 1.0f : 0.0f);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE5);
    glBindTexture(GL_TEXTURE_2D, pine_leaves_tex);
    zero_shader_set_int(&shader, "u_pine_leaves_tex", 5);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE6);
    glBindTexture(GL_TEXTURE_2D, pine_bark_tex);
    zero_shader_set_int(&shader, "u_pine_bark_tex", 6);
    zero_shader_set_float(&shader, "u_has_pine_tex", (pine_leaves_img.is_valid && pine_bark_img.is_valid) ? 1.0f : 0.0f);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE7);
    glBindTexture(GL_TEXTURE_2D, sponsor_tex);
    zero_shader_set_int(&shader, "u_sponsor_tex", 7);
    zero_shader_set_float(&shader, "u_has_sponsor_tex", sponsor_img.is_valid ? 1.0f : 0.0f);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, asphalt_albedo_tex);
    zero_shader_set_int(&shader, "u_asphalt_albedo_tex", 0);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, asphalt_normal_tex);
    zero_shader_set_int(&shader, "u_asphalt_normal_tex", 1);

    if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, asphalt_roughness_tex);
    zero_shader_set_int(&shader, "u_asphalt_roughness_tex", 2);
    zero_shader_set_float(&shader, "u_has_asphalt_tex", (asphalt_albedo_img.is_valid && asphalt_normal_img.is_valid) ? 1.0f : 0.0f);

    // Boost light
    Vec3 bst_pos = vec3_sub(car.position, vec3_scale(car_fwd, 1.85f));
    bst_pos.y = 0.15f;
    zero_shader_set_vec3(&shader, "u_boost_light_pos", bst_pos);
    zero_shader_set_vec3(&shader, "u_boost_light_color", vec3(1.8f, 0.75f, 0.18f));
    zero_shader_set_float(&shader, "u_boost_light_pwr", (target_frame == 3) ? 3.5f : 0.0f);

    // 1. Sky Dome
    glDisable(GL_DEPTH_TEST);
    zero_shader_set_float(&shader, "u_is_sky", 1.0f);
    zero_shader_set_mat4(&shader, "u_model", mat4_translate(cam_pos));
    zero_mesh_draw(&sky_sphere);
    zero_shader_set_float(&shader, "u_is_sky", 0.0f);
    glEnable(GL_DEPTH_TEST);

    // 2. Track & Environment
    Mat4 id_mat = mat4_identity();
    zero_shader_set_mat4(&shader, "u_model", id_mat);

    zero_shader_set_float(&shader, "u_roughness", 0.88f);
    zero_shader_set_float(&shader, "u_metallic", 0.0f);
    zero_shader_set_vec3(&shader, "u_object_color", env.terrain_color);
    zero_shader_set_float(&shader, "u_material_mode", 5.0f);
    zero_mesh_draw(&track_mesh.terrain_mesh);

    zero_shader_set_float(&shader, "u_roughness", 0.70f);
    zero_shader_set_float(&shader, "u_metallic", 0.05f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.18f, 0.18f, 0.20f));
    zero_shader_set_float(&shader, "u_material_mode", 1.0f);
    zero_mesh_draw(&track_mesh.road_mesh);

    zero_shader_set_float(&shader, "u_roughness", 0.35f);
    zero_shader_set_float(&shader, "u_metallic", 0.10f);
    zero_shader_set_vec3(&shader, "u_object_color", env.curb_color);
    zero_shader_set_float(&shader, "u_material_mode", 2.0f);
    zero_mesh_draw(&track_mesh.curbs_mesh);

    zero_shader_set_float(&shader, "u_roughness", 0.30f);
    zero_shader_set_float(&shader, "u_metallic", 0.75f);
    zero_shader_set_vec3(&shader, "u_object_color", env.barrier_color);
    zero_shader_set_float(&shader, "u_material_mode", 4.0f);
    zero_mesh_draw(&track_mesh.barriers_mesh);

    // Keep Armco barriers clean corrugated galvanized steel matching reference
    (void)sponsor_boards_mesh;

    zero_shader_set_float(&shader, "u_roughness", 0.88f);
    zero_shader_set_float(&shader, "u_metallic", 0.0f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.18f, 0.12f, 0.08f));
    zero_shader_set_float(&shader, "u_material_mode", 3.0f);
    zero_mesh_draw(&forest_trunk_mesh);

    zero_shader_set_float(&shader, "u_roughness", 0.62f);
    zero_shader_set_float(&shader, "u_metallic", 0.02f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.12f, 0.38f, 0.15f));
    zero_shader_set_float(&shader, "u_material_mode", 3.5f);
    zero_mesh_draw(&forest_leaves_mesh);

    // Grandstands along straightaway
    zero_shader_set_float(&shader, "u_roughness", 0.50f);
    zero_shader_set_float(&shader, "u_metallic", 0.10f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.75f, 0.76f, 0.80f));
    zero_shader_set_float(&shader, "u_material_mode", 7.0f);
    zero_mesh_draw(&grandstands_mesh);

    // Starting Line Gantry
    Mat4 gantry_mat = mat4_translate(vec3(125.0f, 0.85f, 7.0f));
    zero_shader_set_mat4(&shader, "u_model", gantry_mat);
    zero_shader_set_float(&shader, "u_roughness", 0.28f);
    zero_shader_set_float(&shader, "u_metallic", 0.88f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.65f, 0.68f, 0.72f));
    zero_shader_set_float(&shader, "u_material_mode", 8.0f);
    zero_mesh_draw(&gantry_mesh);
    zero_shader_set_mat4(&shader, "u_model", id_mat);

    // Brake Distance Markers
    zero_shader_set_float(&shader, "u_roughness", 0.20f);
    zero_shader_set_float(&shader, "u_metallic", 0.10f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.96f, 0.96f, 0.98f));
    zero_shader_set_float(&shader, "u_material_mode", 13.0f);
    zero_mesh_draw(&distance_markers_mesh);

    // 3. Drop Shadow & Underglow
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);


    // Gantry Warren Truss Drop Shadow across Track Asphalt (Starting Line)
    zero_shader_set_float(&shader, "u_material_mode", 21.0f);
    Mat4 g_sh_t = mat4_translate(vec3(125.0f, 0.026f, 4.8f));
    Mat4 g_sh_s = mat4_scale(vec3(18.5f, 1.0f, 2.6f));
    zero_shader_set_mat4(&shader, "u_model", mat4_mul(g_sh_t, g_sh_s));
    zero_mesh_draw(&shadow_quad);

    zero_shader_set_float(&shader, "u_material_mode", 20.0f);
    zero_shader_set_float(&shader, "u_roughness", 1.0f);
    Mat4 shadow_t = mat4_translate(vec3(car.position.x, 0.03f, car.position.z));
    Mat4 shadow_s = mat4_scale(vec3(2.6f, 1.0f, 5.2f));
    Mat4 shadow_m = mat4_mul(shadow_t, mat4_mul(car_rot, shadow_s));
    zero_shader_set_mat4(&shader, "u_model", shadow_m);
    zero_mesh_draw(&shadow_quad);

    // Underglow (Cyan rear diffuser glow in all frames; in Frame 3 also add golden boost glow)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    zero_shader_set_float(&shader, "u_material_mode", 18.0f);
    Vec3 ug_col = vec3(0.015f, 0.75f, 1.05f);
    zero_shader_set_vec3(&shader, "u_object_color", ug_col);
    Vec3 ug_p = vec3_sub(car.position, vec3_scale(car_fwd, 1.35f));
    ug_p.y = 0.04f;
    Mat4 ug_t = mat4_translate(ug_p);
    Mat4 ug_s = mat4_scale(vec3(2.2f, 1.0f, 1.4f));
    Mat4 ug_m = mat4_mul(ug_t, mat4_mul(car_rot, ug_s));
    zero_shader_set_mat4(&shader, "u_model", ug_m);
    zero_mesh_draw(&shadow_quad);

    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // 4. Car Body
    Mat4 heave_mat = mat4_translate(vec3(0.0f, car.suspension_heave, 0.0f));
    Mat4 roll_mat  = quat_to_mat4(quat_from_axis_angle(vec3(0.0f, 0.0f, 1.0f), car.chassis_roll));
    Mat4 car_trans = mat4_translate(car.position);
    car.transform = mat4_mul(car_trans, car_rot);
    Mat4 body_transform = mat4_mul(car.transform, mat4_mul(heave_mat, roll_mat));

    zero_shader_set_mat4(&shader, "u_model", body_transform);
    zero_shader_set_float(&shader, "u_roughness", 0.18f);
    zero_shader_set_float(&shader, "u_metallic", 0.82f);
    zero_shader_set_vec3(&shader, "u_object_color", vec3(0.68f, 0.38f, 0.42f));
    zero_shader_set_float(&shader, "u_brake_glow", 0.5f);
    zero_shader_set_int(&shader, "u_car_damage", 0);
    zero_shader_set_float(&shader, "u_material_mode", 0.0f);
    zero_mesh_draw(&car_mesh);

    // 5. Wheels
    for (int w = 0; w < 4; ++w) {
        ZeroWheel *wh = &car.wheels[w];
        Vec3 wh_local = vec3(wh->hardpoint.x, wh->hardpoint.y - wh->current_length, wh->hardpoint.z);
        Mat4 wh_t = mat4_translate(wh_local);
        Mat4 wh_s = mat4_identity();
        if (wh->is_front) {
            wh_s = quat_to_mat4(quat_from_axis_angle(vec3(0, 1, 0), car.visual_steer_angle));
        }
        Mat4 wh_side = (wh->hardpoint.x > 0.0f) ? quat_to_mat4(quat_from_axis_angle(vec3(0, 1, 0), 3.14159265f)) : mat4_identity();
        Mat4 wh_mat = mat4_mul(car.transform, mat4_mul(wh_t, mat4_mul(wh_s, wh_side)));
        zero_shader_set_mat4(&shader, "u_model", wh_mat);
        zero_shader_set_float(&shader, "u_roughness", 0.40f);
        zero_shader_set_float(&shader, "u_metallic", 0.75f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.12f, 0.13f, 0.15f));
        zero_shader_set_float(&shader, "u_material_mode", 6.0f);
        zero_mesh_draw(&wheel_mesh);
    }

    // 6. Particles
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);
    Vec3 cam_r = vec3(view.m[0], view.m[4], view.m[8]);
    Vec3 cam_u = vec3(view.m[1], view.m[5], view.m[9]);
    Vec3 cam_f = vec3(-view.m[2], -view.m[6], -view.m[10]);
    Mat4 inv_cam_view = mat4_identity();
    inv_cam_view.m[0] = cam_r.x; inv_cam_view.m[1] = cam_r.y; inv_cam_view.m[2] = cam_r.z;
    inv_cam_view.m[4] = cam_u.x; inv_cam_view.m[5] = cam_u.y; inv_cam_view.m[6] = cam_u.z;
    inv_cam_view.m[8] = -cam_f.x; inv_cam_view.m[9] = -cam_f.y; inv_cam_view.m[10] = -cam_f.z;

    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    zero_shader_set_float(&shader, "u_material_mode", 9.0f);
    zero_shader_set_float(&shader, "u_metallic", 0.0f);
    for (int i = 0; i < MAX_PARTICLES; ++i) {
        if (!ps.particles[i].active) continue;
        ZeroParticle *p = &ps.particles[i];
        if (p->color.x > 1.05f || p->color.y > 1.05f || p->color.z > 1.05f) continue;
        Mat4 p_trans = mat4_translate(p->pos);
        Mat4 p_scale = mat4_scale(vec3(p->size, p->size, 1.0f));
        Mat4 p_mat = mat4_mul(p_trans, mat4_mul(inv_cam_view, p_scale));
        zero_shader_set_mat4(&shader, "u_model", p_mat);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(p->color.x, p->color.y, p->color.z));
        zero_shader_set_float(&shader, "u_roughness", (p->life / p->max_life) * p->color.w);
        zero_mesh_draw(&ps.quad_mesh);
    }

    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    for (int i = 0; i < MAX_PARTICLES; ++i) {
        if (!ps.particles[i].active) continue;
        ZeroParticle *p = &ps.particles[i];
        if (p->color.x <= 1.05f && p->color.y <= 1.05f && p->color.z <= 1.05f) continue;
        Mat4 p_trans = mat4_translate(p->pos);
        float spd = vec3_length(p->vel);
        Mat4 p_mat;
        if (p->has_gravity && spd > 1.5f) {
            zero_shader_set_float(&shader, "u_metallic", 1.0f);
            Vec3 T = vec3_scale(p->vel, -1.0f / spd);
            Vec3 C = vec3_sub(cam_pos, p->pos);
            float c_len = vec3_length(C);
            if (c_len > 0.01f) C = vec3_scale(C, 1.0f / c_len);
            Vec3 R = vec3_cross(T, C);
            float r_len = vec3_length(R);
            if (r_len > 0.01f) R = vec3_scale(R, 1.0f / r_len);
            Vec3 N = vec3_cross(R, T);

            Mat4 rot = mat4_identity();
            rot.m[0] = R.x; rot.m[1] = R.y; rot.m[2] = R.z;
            rot.m[4] = T.x; rot.m[5] = T.y; rot.m[6] = T.z;
            rot.m[8] = N.x; rot.m[9] = N.y; rot.m[10] = N.z;

            float streak_len = fminf(2.4f, 0.35f + spd * 0.045f);
            Mat4 p_scale = mat4_scale(vec3(0.022f, streak_len, 1.0f));
            Mat4 p_shift = mat4_translate(vec3(0.0f, 0.5f, 0.0f));
            p_mat = mat4_mul(p_trans, mat4_mul(rot, mat4_mul(p_scale, p_shift)));
        } else {
            zero_shader_set_float(&shader, "u_metallic", 0.5f);
            Mat4 p_scale = mat4_scale(vec3(p->size, p->size, 1.0f));
            p_mat = mat4_mul(p_trans, mat4_mul(inv_cam_view, p_scale));
        }
        zero_shader_set_mat4(&shader, "u_model", p_mat);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(p->color.x, p->color.y, p->color.z));
        zero_shader_set_float(&shader, "u_roughness", (p->life / p->max_life) * p->color.w);
        zero_mesh_draw(&ps.quad_mesh);
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    // Postprocess End & Render
    zero_postprocess_end();
    zero_postprocess_render(&hdr_pp, &pp_cfg);

    // 7. Render 2D HUD
    zero_game_ui_render(&gui, &telem, 1280.0f, 720.0f, 0, 0, false, 0.016f);

    // 8. Capture pixels
    uint8_t *pixels = malloc(1280 * 720 * 3);
    glReadPixels(0, 0, 1280, 720, GL_RGB, GL_UNSIGNED_BYTE, pixels);

    char out_path[512];
    if (argc > 2) {
        snprintf(out_path, sizeof(out_path), "%s", argv[2]);
    } else {
        snprintf(out_path, sizeof(out_path), "build/keyframe%d.ppm", target_frame);
    }
    if (save_ppm(out_path, pixels, 1280, 720)) {
        printf("Successfully captured keyframe %d to %s\n", target_frame, out_path);
    }

    free(pixels);
    zero_game_ui_shutdown(&gui);
    zero_postprocess_destroy(&hdr_pp);
    zero_shader_destroy(&shader);
    zero_arena_destroy(&arena);
    zero_platform_shutdown(&platform);
    return 0;
}
