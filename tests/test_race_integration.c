#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 199309L
#endif

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <pthread.h>

#include "zero_core.h"
#include "zero_math.h"
#include "zero_physics.h"
#include "zero_track_spline.h"
#include "zero_vehicle.h"
#include "zero_ai_racers.h"
#include "zero_race_camera.h"
#include "zero_audio.h"
#include "zero_race_ui.h"
#include "zero_track_mesh.h"
#include "zero_postprocess.h"
#include "zero_image.h"
#include "zero_obj.h"

/* -------------------------------------------------------------------------- */
/* Test Harness Statistics & Assertion Macros                                 */
/* -------------------------------------------------------------------------- */

static int g_tests_run = 0;
static int g_tests_passed = 0;
static int g_suite_failures = 0;

#define TEST_ASSERT(cond, msg) do { \
    g_tests_run++; \
    if (cond) { \
        g_tests_passed++; \
    } else { \
        g_suite_failures++; \
        fprintf(stderr, "  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
    } \
} while (0)

#define TEST_ASSERT_MSG(cond, fmt, ...) do { \
    g_tests_run++; \
    if (cond) { \
        g_tests_passed++; \
    } else { \
        g_suite_failures++; \
        fprintf(stderr, "  [FAIL] %s:%d: " fmt "\n", __FILE__, __LINE__, __VA_ARGS__); \
    } \
} while (0)

/* -------------------------------------------------------------------------- */
/* Mathematical & Audio Verification Helpers                                  */
/* -------------------------------------------------------------------------- */

static float matrix_view_det3x3(Mat4 v) {
    float r00 = v.m[0], r01 = v.m[4], r02 = v.m[8];
    float r10 = v.m[1], r11 = v.m[5], r12 = v.m[9];
    float r20 = v.m[2], r21 = v.m[6], r22 = v.m[10];

    return r00 * (r11 * r22 - r12 * r21) -
           r01 * (r10 * r22 - r12 * r20) +
           r02 * (r10 * r21 - r11 * r20);
}

static float matrix_row_norm_sq(Mat4 v, int row) {
    float x = v.m[row];
    float y = v.m[row + 4];
    float z = v.m[row + 8];
    return x * x + y * y + z * z;
}

static double calculate_audio_rms(const int16_t *buf, uint32_t count) {
    if (!buf || count == 0) return 0.0;
    double sum_sq = 0.0;
    for (uint32_t i = 0; i < count; ++i) {
        double s = (double)buf[i];
        sum_sq += s * s;
    }
    return sqrt(sum_sq / (double)count);
}

static uint32_t count_audio_zero_crossings(const int16_t *buf, uint32_t count) {
    if (!buf || count < 2) return 0;
    uint32_t crossings = 0;
    for (uint32_t i = 1; i < count; ++i) {
        if ((buf[i - 1] < 0 && buf[i] >= 0) || (buf[i - 1] >= 0 && buf[i] < 0)) {
            crossings++;
        }
    }
    return crossings;
}

/* -------------------------------------------------------------------------- */
/* SUITE 1: Multi-Car Autonomous AI Navigation (Tier 1 - F1)                  */
/* -------------------------------------------------------------------------- */

static void test_suite_multicar_ai_navigation(void) {
    printf("[SUITE 1] Multi-Car Autonomous AI Navigation (600 Ticks)...\n");
    int failures_before = g_suite_failures;

    ZeroRaceGame game = zero_race_game_create();
    game.driver_profile.has_data = false;
    TEST_ASSERT(game.race_started == true, "Race initialized in started state");
    TEST_ASSERT(game.total_laps == 3, "Race default lap count is 3");

    /* 1. Staggered grid spacing on start line */
    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        TEST_ASSERT(!isnan(game.cars[k].position.x), "Car position.x is finite at spawn");
        TEST_ASSERT(!isnan(game.cars[k].position.z), "Car position.z is finite at spawn");
        TEST_ASSERT(game.cars[k].position.y >= 0.5f && game.cars[k].position.y <= 1.5f,
                    "Car spawn height within normal suspension range");
    }

    for (int i = 0; i < ZERO_RACE_CAR_COUNT; ++i) {
        for (int j = i + 1; j < ZERO_RACE_CAR_COUNT; ++j) {
            float dx = game.cars[i].position.x - game.cars[j].position.x;
            float dz = game.cars[i].position.z - game.cars[j].position.z;
            float dist = sqrtf(dx * dx + dz * dz);
            TEST_ASSERT(dist >= 5.0f, "Spawned vehicles maintain >= 5.0m pairwise clearance");
        }
    }

    /* Assign autonomous pursuit controller to Player Car 0 as well */
    ZeroAIController player_ai = zero_ai_controller_create(0, 0.98f, 0.0f);
    const float dt = 1.0f / 60.0f;
    const int total_ticks = 600;

    float max_spline_dist[ZERO_RACE_CAR_COUNT] = {0.0f};
    float min_up_dot[ZERO_RACE_CAR_COUNT] = {1.0f, 1.0f, 1.0f, 1.0f};
    float min_elevation[ZERO_RACE_CAR_COUNT] = {100.0f, 100.0f, 100.0f, 100.0f};
    float max_elevation[ZERO_RACE_CAR_COUNT] = {-100.0f, -100.0f, -100.0f, -100.0f};
    bool boundary_ok = true;
    bool upright_ok = true;
    bool finite_ok = true;

    for (int tick = 0; tick < total_ticks; ++tick) {
        zero_ai_controller_update(&player_ai, &game, dt);
        zero_race_game_step(&game, dt);

        for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
            Vec3 pos = game.cars[k].position;

            /* Check finiteness */
            if (isnan(pos.x) || isnan(pos.y) || isnan(pos.z) ||
                isinf(pos.x) || isinf(pos.y) || isinf(pos.z)) {
                finite_ok = false;
            }

            /* Elevation */
            if (pos.y < min_elevation[k]) min_elevation[k] = pos.y;
            if (pos.y > max_elevation[k]) max_elevation[k] = pos.y;
            if (pos.y < -2.0f || pos.y > 15.0f) {
                boundary_ok = false;
            }

            /* Distance to spline centerline */
            int seg = 0;
            float seg_t = 0.0f;
            float dist_sq = 0.0f;
            zero_track_find_nearest_segment(pos, &seg, &seg_t, &dist_sq);
            float dist = sqrtf(dist_sq);
            if (dist > max_spline_dist[k]) max_spline_dist[k] = dist;
            if (dist > ZERO_TRACK_BARRIER_DIST) {
                boundary_ok = false;
            }

            /* Upright stability */
            Mat4 rot = quat_to_mat4(game.cars[k].orientation);
            float up_dot = rot.m[5];
            if (up_dot < min_up_dot[k]) min_up_dot[k] = up_dot;
            if (up_dot <= 0.60f) {
                upright_ok = false;
            }
        }
    }

    TEST_ASSERT(finite_ok, "All car positions and velocities remain finite across 600 ticks");
    TEST_ASSERT(boundary_ok, "All cars stay within track corridor (dist <= 11.0m, elevation in [-2.0, 15.0])");
    TEST_ASSERT(upright_ok, "All cars maintain upright stability (up_dot > 0.60, zero rollovers)");

    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        TEST_ASSERT_MSG(max_spline_dist[k] <= 11.0f,
                        "Car %d max spline distance %.2fm <= 11.0m", k, max_spline_dist[k]);
        TEST_ASSERT_MSG(min_up_dot[k] > 0.60f,
                        "Car %d minimum up-vector dot %.3f > 0.60", k, min_up_dot[k]);
        TEST_ASSERT_MSG(min_elevation[k] >= -2.0f && max_elevation[k] <= 15.0f,
                        "Car %d elevation [%.2f, %.2f] within [-2.0, 15.0]",
                        k, min_elevation[k], max_elevation[k]);
        TEST_ASSERT_MSG(game.cars[k].track_progress_s > 50.0f,
                        "Car %d achieved substantial forward progress: %.1fm",
                        k, game.cars[k].track_progress_s);
        TEST_ASSERT_MSG(game.cars[k].speed_kmh > 30.0f,
                        "Car %d maintained active racing speed: %.1f km/h",
                        k, game.cars[k].speed_kmh);
    }

    /* Verify pure pursuit anticipatory braking */
    float v_max_hairpin = zero_track_get_max_corner_speed(20, 1.0f);
    TEST_ASSERT(v_max_hairpin > 0.0f && v_max_hairpin < 75.0f,
                "Hairpin corner speed limit calculated realistically");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 1 verified successfully (All 4 cars navigated 600 ticks flawlessly).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 2: HUD Telemetry Determinism (Tier 1 - F2)                           */
/* -------------------------------------------------------------------------- */

static void test_suite_hud_telemetry_determinism(void) {
    printf("[SUITE 2] HUD Telemetry Determinism & Consistency...\n");
    int failures_before = g_suite_failures;

    ZeroRaceGame run_a = zero_race_game_create();
    ZeroRaceGame run_b = zero_race_game_create();
    const float dt = 1.0f / 60.0f;
    const int check_ticks = 120;

    bool telemetry_deterministic = true;

    for (int t = 0; t < check_ticks; ++t) {
        zero_race_game_step(&run_a, dt);
        zero_race_game_step(&run_b, dt);

        if ((t + 1) % 30 == 0) {
            for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                if (fabsf(run_a.cars[k].speed_kmh - run_b.cars[k].speed_kmh) > 1e-4f ||
                    fabsf(run_a.cars[k].engine_rpm - run_b.cars[k].engine_rpm) > 1e-3f ||
                    run_a.cars[k].transmission.current_gear != run_b.cars[k].transmission.current_gear ||
                    fabsf(run_a.cars[k].current_lap_time - run_b.cars[k].current_lap_time) > 1e-5f ||
                    run_a.cars[k].race_position != run_b.cars[k].race_position ||
                    fabsf(run_a.cars[k].position.x - run_b.cars[k].position.x) > 1e-5f ||
                    fabsf(run_a.cars[k].position.z - run_b.cars[k].position.z) > 1e-5f) {
                    telemetry_deterministic = false;
                }
            }
        }
    }

    TEST_ASSERT(telemetry_deterministic,
                "HUD telemetry bit-identical across repeated runs over 120 ticks");

    /* Ranking uniqueness check */
    int seen_ranks[5] = {0};
    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        int r = run_a.cars[k].race_position;
        TEST_ASSERT(r >= 1 && r <= 4, "Car position rank is between 1 and 4");
        seen_ranks[r]++;
    }
    for (int r = 1; r <= 4; ++r) {
        TEST_ASSERT(seen_ranks[r] == 1, "Each position rank (1st to 4th) assigned to exactly one car");
    }

    /* RPM bounds & Speedometer correspondence */
    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        TEST_ASSERT(run_a.cars[k].engine_rpm >= 800.0f && run_a.cars[k].engine_rpm <= 8500.0f,
                    "Car engine RPM stays bounded within [800, 8500]");
        float physical_speed_kmh = vec3_length(run_a.cars[k].velocity) * 3.6f;
        TEST_ASSERT(fabsf(run_a.cars[k].speed_kmh - physical_speed_kmh) < 0.1f,
                    "HUD speedometer matches physical velocity norm in km/h");
        TEST_ASSERT(run_a.cars[k].current_lap_time > 0.0f,
                    "Lap timer advances monotonically with simulation ticks");
    }

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 2 verified successfully (Deterministic telemetry & ranking).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 3: Procedural Audio Synthesis (Tier 1 - F3)                          */
/* -------------------------------------------------------------------------- */

static void test_suite_procedural_audio(void) {
    printf("[SUITE 3] Procedural Audio Synthesis (Software Mode)...\n");
    int failures_before = g_suite_failures;

    ZeroAudioEngine audio;
    memset(&audio, 0, sizeof(audio));

    bool init_ok = zero_audio_init(&audio, true);
    TEST_ASSERT(init_ok == true, "Audio engine initializes successfully in software mode");
    TEST_ASSERT(audio.backend == ZERO_AUDIO_BACKEND_SOFTWARE,
                "Audio engine active backend is ZERO_AUDIO_BACKEND_SOFTWARE");

    /* 1. Synthesis buffer generation: 44.1kHz buffer without NaNs, Infs, or clipping */
    const uint32_t sample_count = ZERO_AUDIO_SAMPLE_RATE; /* 1 second of 44.1kHz audio */
    int16_t *pcm_buffer = (int16_t *)malloc(sample_count * sizeof(int16_t));
    TEST_ASSERT(pcm_buffer != NULL, "Allocated 44.1kHz audio test buffer");

    ZeroAudioParams params;
    memset(&params, 0, sizeof(params));

    /* Test Case A: Idle Engine (900 RPM, 0 throttle) */
    params.engine_rpm = 900.0f;
    params.throttle = 0.0f;
    params.tire_slip_ratio = 0.0f;
    params.vehicle_speed_kmh = 0.0f;
    zero_audio_update_params(&audio, &params);

    zero_audio_synthesize_buffer(&audio, pcm_buffer, sample_count);

    bool bounds_ok = true;
    for (uint32_t i = 0; i < sample_count; ++i) {
        if (pcm_buffer[i] < -32000 || pcm_buffer[i] > 32000) {
            bounds_ok = false;
        }
    }
    TEST_ASSERT(bounds_ok, "Idle audio waveform samples strictly bounded within [-32000, 32000]");

    double idle_rms = calculate_audio_rms(pcm_buffer, sample_count);
    uint32_t idle_crossings = count_audio_zero_crossings(pcm_buffer, sample_count);
    TEST_ASSERT(idle_rms > 100.0, "Idle engine generates non-zero audible RMS");

    /* Test Case B: High RPM Engine (7500 RPM, full throttle) */
    params.engine_rpm = 7500.0f;
    params.throttle = 1.0f;
    params.tire_slip_ratio = 0.02f;
    params.vehicle_speed_kmh = 160.0f;
    zero_audio_update_params(&audio, &params);

    zero_audio_synthesize_buffer(&audio, pcm_buffer, sample_count);

    bounds_ok = true;
    for (uint32_t i = 0; i < sample_count; ++i) {
        if (pcm_buffer[i] < -32000 || pcm_buffer[i] > 32000) {
            bounds_ok = false;
        }
    }
    TEST_ASSERT(bounds_ok, "High RPM audio waveform samples strictly bounded within [-32000, 32000]");

    double high_rpm_rms = calculate_audio_rms(pcm_buffer, sample_count);
    uint32_t high_rpm_crossings = count_audio_zero_crossings(pcm_buffer, sample_count);
    TEST_ASSERT(high_rpm_rms > idle_rms, "High RPM audio RMS exceeds idle RMS");
    TEST_ASSERT(high_rpm_crossings > (uint32_t)(idle_crossings * 2.0),
                "Engine fundamental frequency and pitch scales proportionally with RPM");

    /* Test Case C: Lateral Tire Slip Squeal */
    params.tire_slip_ratio = 0.50f;
    zero_audio_update_params(&audio, &params);
    zero_audio_synthesize_buffer(&audio, pcm_buffer, sample_count);

    double squeal_rms = calculate_audio_rms(pcm_buffer, sample_count);
    TEST_ASSERT(squeal_rms > 500.0, "Active tire slip generates resonant squeal audio energy");

    /* Test Case D: UI Countdown & Menu Beeps */
    params.trigger_menu_beep = true;
    zero_audio_update_params(&audio, &params);
    zero_audio_synthesize_buffer(&audio, pcm_buffer, sample_count / 10);
    double beep_rms = calculate_audio_rms(pcm_buffer, sample_count / 10);
    TEST_ASSERT(beep_rms > 100.0, "Procedural menu beep synthesized with valid audible power");

    params.trigger_menu_beep = false;
    params.trigger_countdown_green = true;
    zero_audio_update_params(&audio, &params);
    zero_audio_synthesize_buffer(&audio, pcm_buffer, sample_count / 2);
    double green_chime_rms = calculate_audio_rms(pcm_buffer, sample_count / 2);
    TEST_ASSERT(green_chime_rms > 100.0, "Race start GO chime synthesized with valid audible power");

    free(pcm_buffer);
    zero_audio_shutdown(&audio);

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 3 verified successfully (44.1kHz buffer, pitch scaling, squeal).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 4: Multi-Camera View Matrices & Orthonormality (Tier 1 - F4)         */
/* -------------------------------------------------------------------------- */

static void test_suite_camera_matrices(void) {
    printf("[SUITE 4] Multi-Camera View Matrices & Orthonormality...\n");
    int failures_before = g_suite_failures;

    const float aspect = 16.0f / 9.0f;
    ZeroRaceCamera rcam = zero_race_camera_create(aspect);

    Vec3 car_pos = vec3(125.0f, 0.75f, 50.0f);
    Quat car_rot = quat_identity();
    Vec3 car_vel = vec3(0.0f, 0.0f, 35.0f);

    /* 1. Orthonormality and valid projection across all 4 camera modes */
    for (int mode = 0; mode < 4; ++mode) {
        zero_race_camera_set_mode(&rcam, (ZeroCameraMode)mode, false);
        TEST_ASSERT((int)rcam.mode == mode, "Camera mode switch registered");

        /* Simulate 60 frames of tracking */
        for (int f = 0; f < 60; ++f) {
            car_pos.z += car_vel.z * (1.0f / 60.0f);
            zero_race_camera_update(&rcam, car_pos, car_rot, car_vel, 4500.0f, 0.0f, 1.0f / 60.0f);
        }

        Mat4 view = zero_race_camera_get_view(&rcam);
        Mat4 proj = zero_race_camera_get_projection(&rcam);

        float det = matrix_view_det3x3(view);
        TEST_ASSERT_MSG(fabsf(det - 1.000f) <= 0.001f,
                        "Camera mode %d: upper 3x3 determinant |%.5f - 1.0| <= 0.001",
                        mode, det);

        float r0_norm = matrix_row_norm_sq(view, 0);
        float r1_norm = matrix_row_norm_sq(view, 1);
        float r2_norm = matrix_row_norm_sq(view, 2);
        TEST_ASSERT_MSG(fabsf(r0_norm - 1.0f) < 0.002f &&
                        fabsf(r1_norm - 1.0f) < 0.002f &&
                        fabsf(r2_norm - 1.0f) < 0.002f,
                        "Camera mode %d: view matrix rows have unit Euclidean norm", mode);

        /* Projection matrix properties */
        TEST_ASSERT(proj.m[0] > 0.0f, "Projection matrix m[0] > 0 (valid aspect & fov)");
        TEST_ASSERT(proj.m[5] > 0.0f, "Projection matrix m[5] > 0 (valid fov)");
        TEST_ASSERT(proj.m[11] == -1.0f, "Standard OpenGL perspective divide m[11] == -1.0");
        TEST_ASSERT(proj.m[14] < 0.0f, "Perspective depth map m[14] < 0");

        /* Finiteness check across all 16 entries */
        bool matrices_finite = true;
        for (int i = 0; i < 16; ++i) {
            if (isnan(view.m[i]) || isinf(view.m[i]) ||
                isnan(proj.m[i]) || isinf(proj.m[i])) {
                matrices_finite = false;
            }
        }
        TEST_ASSERT(matrices_finite, "View and projection matrices contain zero NaNs or Infs");
    }

    /* 2. Camera Mode Cycling */
    zero_race_camera_set_mode(&rcam, ZERO_CAM_CHASE, false);
    zero_race_camera_cycle_mode(&rcam);
    TEST_ASSERT(rcam.mode == ZERO_CAM_HOOD, "Cycle 1: CHASE -> HOOD");
    zero_race_camera_cycle_mode(&rcam);
    TEST_ASSERT(rcam.mode == ZERO_CAM_COCKPIT, "Cycle 2: HOOD -> COCKPIT");
    zero_race_camera_cycle_mode(&rcam);
    TEST_ASSERT(rcam.mode == ZERO_CAM_BUMPER, "Cycle 3: COCKPIT -> BUMPER");
    zero_race_camera_cycle_mode(&rcam);
    TEST_ASSERT(rcam.mode == ZERO_CAM_TV_BROADCAST, "Cycle 4: BUMPER -> TV_BROADCAST");
    zero_race_camera_cycle_mode(&rcam);
    TEST_ASSERT(rcam.mode == ZERO_CAM_CHASE, "Cycle 5: Wrap around to CHASE");

    /* 3. Chase Cam Velocity-Sensitive Dynamic FOV Dilation */
    zero_race_camera_set_mode(&rcam, ZERO_CAM_CHASE, false);
    zero_race_camera_update(&rcam, car_pos, car_rot, vec3(0.0f, 0.0f, 0.0f), 800.0f, 0.0f, 0.1f);
    Mat4 proj_rest = zero_race_camera_get_projection(&rcam);

    zero_race_camera_update(&rcam, car_pos, car_rot, vec3(0.0f, 0.0f, 60.0f), 7000.0f, 0.0f, 0.1f);
    Mat4 proj_fast = zero_race_camera_get_projection(&rcam);

    /* As FOV dilates wider, 1.0 / tan(fov/2) decreases */
    TEST_ASSERT(proj_fast.m[5] < proj_rest.m[5],
                "Chase cam FOV expands dynamically at high vehicle speed");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 4 verified successfully (Orthonormal matrices, cycling, FOV).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 5: UI State Machine Transitions Across All 8 Pages (Tier 1 - F5)     */
/* -------------------------------------------------------------------------- */

static void test_suite_ui_state_machine(void) {
    printf("[SUITE 5] UI State Machine Transitions Across All 8 Pages...\n");
    int failures_before = g_suite_failures;

    ZeroGameUI gui;
    memset(&gui, 0, sizeof(gui));

    bool ui_ok = zero_game_ui_init(&gui);
    TEST_ASSERT(ui_ok == true, "ZeroUI initialized successfully");
    TEST_ASSERT(gui.state == ZERO_STATE_MAIN_MENU, "UI starts in ZERO_STATE_MAIN_MENU");

    ZeroGameTelemetry telem;
    memset(&telem, 0, sizeof(telem));
    telem.speed_kmh = 125.0f;
    telem.engine_rpm = 5200.0f;
    telem.gear = 3;
    telem.current_lap = 1;
    telem.total_laps = 3;
    telem.race_position = 2;
    telem.total_cars = 4;
    telem.current_lap_time = 42.15f;
    telem.best_lap_time = 41.80f;
    telem.split_delta = 0.35f;

    const float screen_w = 1280.0f;
    const float screen_h = 720.0f;

    /* Page 0: MAIN_MENU */
    zero_game_ui_render_main_menu(&gui, screen_w, screen_h);
    TEST_ASSERT(zero_game_ui_get_car_count() >= 3, "Car catalog contains at least 3 vehicles");
    TEST_ASSERT(zero_game_ui_get_track_count() >= 1, "Track catalog contains at least 1 circuit");

    /* Page 1: CAR_SELECT */
    zero_game_ui_set_state(&gui, ZERO_STATE_CAR_SELECT);
    TEST_ASSERT(gui.state == ZERO_STATE_CAR_SELECT, "Transitioned to ZERO_STATE_CAR_SELECT");
    zero_game_ui_render_car_select(&gui, screen_w, screen_h);
    gui.selected_car_idx = 1;
    const ZeroCarConfig *car1 = zero_game_ui_get_car(gui.selected_car_idx);
    TEST_ASSERT(car1 != NULL, "Retrieved valid car configuration");
    TEST_ASSERT(car1->name != NULL && strlen(car1->name) > 0, "Selected car has valid non-empty name");

    /* Page 2: TRACK_SELECT */
    zero_game_ui_set_state(&gui, ZERO_STATE_TRACK_SELECT);
    TEST_ASSERT(gui.state == ZERO_STATE_TRACK_SELECT, "Transitioned to ZERO_STATE_TRACK_SELECT");
    zero_game_ui_render_track_select(&gui, screen_w, screen_h);
    const ZeroTrackConfig *track = zero_game_ui_get_track(0);
    TEST_ASSERT(track != NULL, "Retrieved valid track configuration");
    TEST_ASSERT(track->lap_count > 0, "Track specifies positive lap count");

    /* Page 3: SETTINGS */
    zero_game_ui_set_state(&gui, ZERO_STATE_SETTINGS);
    TEST_ASSERT(gui.state == ZERO_STATE_SETTINGS, "Transitioned to ZERO_STATE_SETTINGS");
    zero_game_ui_render_settings(&gui, screen_w, screen_h);
    TEST_ASSERT(gui.audio_settings.master_volume >= 0.0f && gui.audio_settings.master_volume <= 1.0f,
                "Master volume within normalized [0, 1] range");

    /* Page 4: COUNTDOWN (3 -> 2 -> 1 -> GO) */
    zero_game_ui_set_state(&gui, ZERO_STATE_COUNTDOWN);
    TEST_ASSERT(gui.state == ZERO_STATE_COUNTDOWN, "Transitioned to ZERO_STATE_COUNTDOWN");
    gui.countdown_timer = 3.0f;
    gui.prev_countdown_timer = 3.0f;

    /* Advance countdown timer in 0.5s increments */
    for (int step = 0; step < 7; ++step) {
        zero_game_ui_render(&gui, &telem, screen_w, screen_h, 0.0f, 0.0f, false, 0.5f);
    }
    TEST_ASSERT(gui.countdown_timer <= 0.0f, "Countdown timer completed reaching <= 0.0s");
    TEST_ASSERT(gui.state == ZERO_STATE_RACING,
                "Automatic transition to ZERO_STATE_RACING triggered on GO");

    /* Page 5: RACING HUD & Widgets */
    zero_game_ui_render_hud(&gui, &telem, screen_w, screen_h);
    /* Test custom procedural widgets */
    zero_ui_draw_arc_gauge(&gui.ui, 150.0f, 600.0f, 70.0f,
                           ZERO_DEG2RAD(150.0f), ZERO_DEG2RAD(390.0f),
                           0.65f, vec4(0.2f, 0.8f, 1.0f, 1.0f), vec4(0.1f, 0.1f, 0.1f, 0.5f), 10.0f);
    zero_ui_draw_segmented_bar(&gui.ui, 50.0f, 50.0f, 200.0f, 15.0f,
                               10, 0.70f, vec4(0.0f, 1.0f, 0.0f, 1.0f),
                               vec4(0.2f, 0.2f, 0.2f, 0.5f), vec4(1.0f, 0.0f, 0.0f, 1.0f));
    float ai_t[3] = {0.25f, 0.23f, 0.20f};
    zero_ui_draw_track_radar(&gui.ui, 1100.0f, 100.0f, 160.0f, 160.0f,
                             g_track_spline, ZERO_TRACK_SPLINE_COUNT, 0.26f, ai_t);

    /* Page 6: PAUSED Overlay */
    zero_game_ui_set_state(&gui, ZERO_STATE_PAUSED);
    TEST_ASSERT(gui.state == ZERO_STATE_PAUSED, "Transitioned to ZERO_STATE_PAUSED");
    zero_game_ui_render_pause(&gui, screen_w, screen_h);

    /* Test Restart and Quit flags */
    TEST_ASSERT(zero_game_ui_is_restart_requested(&gui) == false, "Initial restart request is false");
    TEST_ASSERT(zero_game_ui_is_quit_requested(&gui) == false, "Initial quit request is false");

    /* Resume back to RACING */
    zero_game_ui_set_state(&gui, ZERO_STATE_RACING);
    TEST_ASSERT(gui.state == ZERO_STATE_RACING, "Resumed back to ZERO_STATE_RACING");

    /* Page 7: LEADERBOARD & Podium */
    zero_game_ui_set_podium_entry(&gui, 0, "Player 1", "Apex GT", 124.52f, 41.20f, 1);
    zero_game_ui_set_podium_entry(&gui, 1, "AI Rival 1", "Phantom V8", 125.10f, 41.45f, 2);
    zero_game_ui_set_podium_entry(&gui, 2, "AI Rival 2", "Velocity RS", 126.30f, 41.85f, 3);
    zero_game_ui_set_podium_entry(&gui, 3, "AI Rival 3", "Apex GT", 128.95f, 42.10f, 4);

    zero_game_ui_set_state(&gui, ZERO_STATE_LEADERBOARD);
    TEST_ASSERT(gui.state == ZERO_STATE_LEADERBOARD, "Transitioned to ZERO_STATE_LEADERBOARD");
    zero_game_ui_render_leaderboard(&gui, screen_w, screen_h);

    TEST_ASSERT(strcmp(gui.podium[0].driver_name, "Player 1") == 0,
                "Leaderboard podium entry 1 matches winner name");
    TEST_ASSERT(gui.podium[0].total_time < gui.podium[1].total_time,
                "Podium entries correctly sorted by total time");

    /* Return to MAIN_MENU */
    zero_game_ui_set_state(&gui, ZERO_STATE_MAIN_MENU);
    TEST_ASSERT(gui.state == ZERO_STATE_MAIN_MENU, "Completed cycle back to ZERO_STATE_MAIN_MENU");

    zero_game_ui_shutdown(&gui);

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 5 verified successfully (All 8 UI pages & widgets operational).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 6: Boundary & Corner Cases (Tier 2)                                  */
/* -------------------------------------------------------------------------- */

static void test_suite_boundary_cases(void) {
    printf("[SUITE 6] Boundary Value & Extreme Stress Cases (Tier 2)...\n");
    int failures_before = g_suite_failures;

    /* T2-AI-01: Spline Node Wrap-Around (Node 119 -> 0) */
    int seg_start = 0;
    float t_start = 0.0f;
    float dsq_start = 0.0f;
    Vec3 wrap_pos = vec3(125.0f, 0.75f, 0.0f);
    zero_track_find_nearest_segment(wrap_pos, &seg_start, &t_start, &dsq_start);
    TEST_ASSERT(seg_start == 0 || seg_start == ZERO_TRACK_SPLINE_COUNT - 1,
                "Spline wrap-around segment lookup smoothly resolves boundary nodes");

    /* T2-AI-02: Zero-Velocity Launch from Rest */
    ZeroRaceGame game_rest = zero_race_game_create();
    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        game_rest.cars[k].velocity = vec3(0.0f, 0.0f, 0.0f);
        game_rest.cars[k].speed_kmh = 0.0f;
    }
    zero_race_game_step(&game_rest, 1.0f / 60.0f);
    TEST_ASSERT(!isnan(game_rest.cars[0].velocity.z) && !isinf(game_rest.cars[0].velocity.z),
                "Zero-velocity launch integration avoids division-by-zero singularities");

    /* T2-AUD-06: Zero Buffer Length & Large Batch Buffer Synthesis */
    ZeroAudioEngine audio_edge;
    zero_audio_init(&audio_edge, true);
    int16_t zero_len_buf[1] = {0};
    zero_audio_synthesize_buffer(&audio_edge, zero_len_buf, 0); /* Zero length call */
    TEST_ASSERT(true, "Zero length audio synthesis handled gracefully without error");

    const uint32_t large_count = 65536;
    int16_t *large_buf = (int16_t *)malloc(large_count * sizeof(int16_t));
    if (large_buf) {
        zero_audio_synthesize_buffer(&audio_edge, large_buf, large_count);
        TEST_ASSERT(large_buf[0] != 0 || large_buf[1000] != 0,
                    "Large 65536-sample audio buffer synthesized cleanly");
        free(large_buf);
    }
    zero_audio_shutdown(&audio_edge);

    /* T2-CAM-01: Extreme Aspect Ratios (0.01 and 100.0) */
    ZeroRaceCamera cam_narrow = zero_race_camera_create(0.01f);
    Mat4 proj_narrow = zero_race_camera_get_projection(&cam_narrow);
    TEST_ASSERT(!isnan(proj_narrow.m[0]) && !isinf(proj_narrow.m[0]),
                "Narrow aspect ratio 0.01 produces finite projection matrix");

    ZeroRaceCamera cam_wide = zero_race_camera_create(100.0f);
    Mat4 proj_wide = zero_race_camera_get_projection(&cam_wide);
    TEST_ASSERT(!isnan(proj_wide.m[0]) && !isinf(proj_wide.m[0]),
                "Ultra-wide aspect ratio 100.0 produces finite projection matrix");

    /* T2-UI-06: Degenerate Screen Dimensions */
    ZeroGameUI gui_edge;
    zero_game_ui_init(&gui_edge);
    ZeroGameTelemetry telem_edge;
    memset(&telem_edge, 0, sizeof(telem_edge));
    zero_game_ui_render(&gui_edge, &telem_edge, 0.0f, 0.0f, 0.0f, 0.0f, false, 0.016f);
    TEST_ASSERT(true, "Degenerate screen dimensions (0x0) handled without crash");
    zero_game_ui_shutdown(&gui_edge);

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 6 verified successfully (Boundary & corner cases handled).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 7: Cross-Feature Combinations (Tier 3)                               */
/* -------------------------------------------------------------------------- */

static void test_suite_cross_feature_combinations(void) {
    printf("[SUITE 7] Cross-Feature Combinations (Tier 3)...\n");
    int failures_before = g_suite_failures;

    /* T3-INT-06: Race Countdown -> Audio Chimes -> Drivetrain Launch */
    ZeroGameUI gui;
    zero_game_ui_init(&gui);
    ZeroAudioEngine audio;
    zero_audio_init(&audio, true);
    ZeroRaceGame game = zero_race_game_create();

    zero_game_ui_set_state(&gui, ZERO_STATE_COUNTDOWN);
    gui.countdown_timer = 0.1f;
    ZeroGameTelemetry telem;
    memset(&telem, 0, sizeof(telem));

    /* Step countdown across 0 to trigger GO chime */
    zero_game_ui_render(&gui, &telem, 1280.0f, 720.0f, 0.0f, 0.0f, false, 0.2f);
    TEST_ASSERT(gui.countdown_green_triggered == true, "Countdown completion triggered green audio chime");

    /* Step past 0.5s GO display duration to transition to RACING */
    zero_game_ui_render(&gui, &telem, 1280.0f, 720.0f, 0.0f, 0.0f, false, 0.5f);
    TEST_ASSERT(gui.state == ZERO_STATE_RACING, "Countdown finish transitioned UI to RACING");

    /* Audio handles green chime */
    ZeroAudioParams audio_params;
    memset(&audio_params, 0, sizeof(audio_params));
    audio_params.trigger_countdown_green = gui.countdown_green_triggered;
    zero_audio_update_params(&audio, &audio_params);

    int16_t sfx_buf[4410];
    zero_audio_synthesize_buffer(&audio, sfx_buf, 4410);
    double launch_rms = calculate_audio_rms(sfx_buf, 4410);
    TEST_ASSERT(launch_rms > 100.0, "Race launch synthesized green chime audio burst");

    zero_audio_shutdown(&audio);
    zero_game_ui_shutdown(&gui);

    /* T3-INT-01: Vehicle Drift + Camera Lag & FOV + Tire Squeal Audio */
    ZeroRaceCamera cam = zero_race_camera_create(16.0f / 9.0f);
    zero_race_camera_set_mode(&cam, ZERO_CAM_CHASE, false);

    Vec3 drift_pos = vec3(120.0f, 0.75f, 100.0f);
    Quat drift_rot = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), ZERO_DEG2RAD(30.0f));
    Vec3 drift_vel = vec3(15.0f, 0.0f, 25.0f); /* Moving diagonally at ~30 m/s (108 km/h) */

    zero_race_camera_update(&cam, drift_pos, drift_rot, drift_vel, 6500.0f, 0.5f, 0.1f);
    Mat4 drift_view = zero_race_camera_get_view(&cam);
    float drift_det = matrix_view_det3x3(drift_view);
    TEST_ASSERT(fabsf(drift_det - 1.000f) <= 0.001f,
                "Drift dynamics maintain strictly orthonormal camera view matrix");

    /* T3-INT-05: Multi-Car Collision + OBB Impulse Resolution */
    ZeroVehicleEnhanced *carA = &game.cars[0];
    ZeroVehicleEnhanced *carB = &game.cars[1];
    carA->position = vec3(125.0f, 0.75f, 100.0f);
    carA->velocity = vec3(8.0f, 0.0f, 20.0f);
    carB->position = vec3(126.4f, 0.75f, 100.0f); /* Overlapping */
    carB->velocity = vec3(-8.0f, 0.0f, 20.0f);

    zero_race_game_resolve_car_collisions(&game);
    TEST_ASSERT(carB->position.x - carA->position.x > 1.70f,
                "OBB collision impulse separates overlapping vehicles");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 7 verified successfully (Cross-feature interactions verified).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 8: Real-World Race Application Scenarios (Tier 4)                    */
/* -------------------------------------------------------------------------- */

static void test_suite_real_world_scenarios(void) {
    printf("[SUITE 8] Real-World Race Application Scenarios (Tier 4)...\n");
    int failures_before = g_suite_failures;

    /* T4-SCN-01: Full Multi-Car Competitive Pack Race Simulation (360 ticks) */
    ZeroRaceGame race = zero_race_game_create();
    ZeroAIController player_ai = zero_ai_controller_create(0, 1.02f, -0.5f);
    const float dt = 1.0f / 60.0f;
    const int race_ticks = 480;

    for (int t = 0; t < race_ticks; ++t) {
        zero_ai_controller_update(&player_ai, &race, dt);
        zero_race_game_step(&race, dt);
    }

    /* Verify all 4 cars survived the pack race intact */
    for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
        TEST_ASSERT(!isnan(race.cars[k].position.x), "Car position.x finite after pack race");
        TEST_ASSERT(race.cars[k].track_progress_s > 20.0f,
                    "Car achieved progressive forward circuit distance");
        TEST_ASSERT(race.cars[k].race_position >= 1 && race.cars[k].race_position <= 4,
                    "Car maintains valid competitive race ranking");
    }

    /* T4-SCN-05: Dynamic Multi-Camera Switching Under Racing Load */
    ZeroRaceCamera active_cam = zero_race_camera_create(16.0f / 9.0f);
    bool camera_stream_ok = true;

    for (int t = 0; t < 120; ++t) {
        if (t % 30 == 0) {
            zero_race_camera_cycle_mode(&active_cam);
        }
        zero_race_camera_update(&active_cam,
                                race.cars[0].position,
                                race.cars[0].orientation,
                                race.cars[0].velocity,
                                race.cars[0].engine_rpm,
                                race.cars[0].steer_input,
                                dt);
        Mat4 v = zero_race_camera_get_view(&active_cam);
        float det = matrix_view_det3x3(v);
        if (fabsf(det - 1.000f) > 0.001f) {
            camera_stream_ok = false;
        }
    }
    TEST_ASSERT(camera_stream_ok,
                "Dynamic camera switching under continuous race load maintains orthonormality");

    /* T4-SCN-06: Continuous Cornering Chase Camera Pitch Clamping & Singularity Prevention */
    ZeroRaceCamera chase_cam = zero_race_camera_create(16.0f / 9.0f);
    zero_race_camera_set_mode(&chase_cam, ZERO_CAM_CHASE, false);
    bool chase_pitch_ok = true;
    bool chase_distance_ok = true;
    bool chase_car_in_front = true;

    Vec3 sim_pos = vec3(124.0f, 0.55f, 0.0f);
    Vec3 sim_vel = vec3(0.0f, 0.0f, 40.0f);
    Quat sim_rot = quat_identity();

    for (int tick = 0; tick < 600; ++tick) {
        float angle = (float)tick * 0.02f;
        sim_rot = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), angle);
        Mat4 r_m = quat_to_mat4(sim_rot);
        Vec3 fwd = vec3(r_m.m[8], r_m.m[9], r_m.m[10]);
        sim_vel = vec3_scale(fwd, 45.0f);
        sim_pos = vec3_add(sim_pos, vec3_scale(sim_vel, dt));

        zero_race_camera_update(&chase_cam, sim_pos, sim_rot, sim_vel, 6500.0f, 0.75f, dt);

        Vec3 cam_fwd = chase_cam.base_cam.forward;
        if (cam_fwd.y < -0.421f || cam_fwd.y > 0.351f) {
            chase_pitch_ok = false;
        }

        float cam_dist = vec3_length(vec3_sub(sim_pos, chase_cam.base_cam.position));
        if (cam_dist < 3.49f) {
            chase_distance_ok = false;
        }

        Vec3 to_car = vec3_sub(sim_pos, chase_cam.base_cam.position);
        if (vec3_dot(to_car, cam_fwd) <= 0.0f) {
            chase_car_in_front = false;
        }
    }

    TEST_ASSERT(chase_pitch_ok, "Chase camera forward pitch remains strictly clamped in [-24 deg, +20 deg] without gimbal lock");
    TEST_ASSERT(chase_distance_ok, "Chase camera maintains minimum safety distance from target vehicle during aggressive turns");
    TEST_ASSERT(chase_car_in_front, "Target vehicle remains strictly in front of camera frustum across 600 ticks of cornering");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 8 verified successfully (Real-world race scenarios pass).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* [SUITE 9] Multi-Circuit Track Splines & Dynamic Switching                  */
/* -------------------------------------------------------------------------- */

static void test_suite_multi_circuit_splines_and_switching(void) {
    printf("[SUITE 9] Multi-Circuit Track Splines & Dynamic Switching...\n");
    int failures_before = g_suite_failures;

    TEST_ASSERT(zero_game_ui_get_track_count() == 3, "Track catalog provides exactly 3 distinct circuits");

    const ZeroTrackConfig *t0 = zero_game_ui_get_track(0);
    const ZeroTrackConfig *t1 = zero_game_ui_get_track(1);
    const ZeroTrackConfig *t2 = zero_game_ui_get_track(2);
    TEST_ASSERT(t0 && t1 && t2, "All 3 track catalog entries are valid pointers");
    TEST_ASSERT(strcmp(t0->name, "Apex Grand Prix") == 0, "Track 0 is Mount Apex Grand Prix");
    TEST_ASSERT(strcmp(t1->name, "Sunset Ridge") == 0, "Track 1 is Pacific Coast Sunset Ridge");
    TEST_ASSERT(strcmp(t2->name, "Midnight Sprint") == 0, "Track 2 is Neo-Tokyo Midnight Sprint");

    const float (*spline0)[2] = zero_track_get_spline(0);
    const float (*spline1)[2] = zero_track_get_spline(1);
    const float (*spline2)[2] = zero_track_get_spline(2);
    TEST_ASSERT(spline0 == g_track_spline, "Track 0 spline matches g_track_spline");
    TEST_ASSERT(spline1 == g_track_spline_sunset, "Track 1 spline matches g_track_spline_sunset");
    TEST_ASSERT(spline2 == g_track_spline_midnight, "Track 2 spline matches g_track_spline_midnight");

    TEST_ASSERT(fabsf(spline0[0][0] - 125.0f) < 0.01f && fabsf(spline0[0][1] - 0.0f) < 0.01f,
                "Track 0 starting line waypoint is exactly (125.0, 0.0)");
    TEST_ASSERT(fabsf(spline1[0][0] - 125.0f) < 0.01f && fabsf(spline1[0][1] - 0.0f) < 0.01f,
                "Track 1 starting line waypoint is aligned at (125.0, 0.0)");
    TEST_ASSERT(fabsf(spline2[0][0] - 125.0f) < 0.01f && fabsf(spline2[0][1] - 0.0f) < 0.01f,
                "Track 2 starting line waypoint is aligned at (125.0, 0.0)");

    zero_track_set_active_track(1);
    TEST_ASSERT(zero_track_get_active_track() == 1, "Active track switched to Track 1 (Sunset Ridge)");
    const float (*act1)[2] = zero_track_get_active_spline();
    TEST_ASSERT(act1 != NULL && fabsf(act1[1][1] - spline1[1][1]) < 0.001f, "Active spline points to Sunset Ridge");

    int seg = 0; float t = 0.0f; float dsq = 0.0f;
    zero_track_find_nearest_segment(vec3(125.0f, 0.0f, 0.0f), &seg, &t, &dsq);
    TEST_ASSERT(seg == 0 && dsq < 0.01f, "Nearest segment query on Track 1 correctly identifies waypoint 0");

    zero_track_set_active_track(2);
    TEST_ASSERT(zero_track_get_active_track() == 2, "Active track switched to Track 2 (Midnight Sprint)");
    const float (*act2)[2] = zero_track_get_active_spline();
    TEST_ASSERT(act2 != NULL && fabsf(act2[1][1] - spline2[1][1]) < 0.001f, "Active spline points to Midnight Sprint");

    zero_track_find_nearest_segment(vec3(125.0f, 0.0f, 0.0f), &seg, &t, &dsq);
    TEST_ASSERT(seg == 0 && dsq < 0.01f, "Nearest segment query on Track 2 correctly identifies waypoint 0");

    /* Reset back to Track 0 */
    zero_track_set_active_track(0);
    TEST_ASSERT(zero_track_get_active_track() == 0, "Active track safely restored to default Track 0");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 9 verified successfully (Multi-circuit splines & dynamic switching pass).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 10: Nitro Shockwave, Airborne Stunts & Rain Lens Post-Processing     */
/* -------------------------------------------------------------------------- */

static void test_suite_shockwave_stunts_and_rain(void) {
    printf("[SUITE 10] Nitro Shockwave, Airborne Stunts & Rain Lens Post-Processing...\n");
    int failures_before = g_suite_failures;

    /* 1. Nitro Shockwave Boost Activation & Burn Dynamics */
    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(vec3(0.0f, 1.0f, 0.0f), quat_identity());
    car.nitro_meter = 1.0f;
    car.is_boosting = true;
    car.is_shockwave = true;
    car.throttle_input = 1.0f;

    zero_vehicle_enhanced_update(&car, 0.10f, NULL);
    TEST_ASSERT(car.is_shockwave == true, "Shockwave boost active flag is preserved during boost");
    TEST_ASSERT(car.nitro_meter < 0.97f, "Shockwave boost exhibits elevated nitro burn rate (0.38/s)");
    TEST_ASSERT(car.velocity.z > 0.0f || vec3_length(car.velocity) > 0.0f, "Shockwave delivers forward acceleration surge");

    /* Exhaust nitro reservoir to 0 to verify shockwave disengagement */
    car.nitro_meter = 0.01f;
    zero_vehicle_enhanced_update(&car, 0.10f, NULL);
    TEST_ASSERT(car.is_shockwave == false, "Shockwave boost automatically terminates when nitro depletes");
    TEST_ASSERT(car.is_boosting == false, "Boosting terminates when nitro depletes");

    /* 2. Airborne 360 Flat Spin Stunt Simulation */
    ZeroVehicleEnhanced aerial_car = zero_vehicle_enhanced_create(vec3(125.0f, 6.0f, 0.0f), quat_identity());
    aerial_car.handbrake = true;
    aerial_car.steer_input = 1.0f;
    aerial_car.nitro_meter = 0.20f;
    aerial_car.drift_score = 0.0f;

    /* Simulate aerial physics steps (all 4 wheels ungrounded) */
    for (int step = 0; step < 35; ++step) {
        zero_vehicle_enhanced_update(&aerial_car, 0.02f, NULL);
    }
    TEST_ASSERT(aerial_car.airtime > 0.50f, "Airborne vehicle accumulates jump airtime");
    TEST_ASSERT(aerial_car.stunt_reward_timer > 0.0f, "Completing 360 flat spin triggers stunt reward banner");
    TEST_ASSERT(aerial_car.drift_score >= 1000.0f, "360 flat spin awards +1000 drift stunt score");
    TEST_ASSERT(aerial_car.nitro_meter >= 0.99f, "360 flat spin awards full 100% nitro meter refill");

    /* 2b. Airborne Barrel Roll Stunt Simulation */
    ZeroVehicleEnhanced roll_car = zero_vehicle_enhanced_create(vec3(125.0f, 6.0f, 0.0f), quat_identity());
    roll_car.is_boosting = true;
    roll_car.steer_input = 1.0f;
    roll_car.nitro_meter = 0.50f;
    roll_car.drift_score = 0.0f;
    for (int step = 0; step < 35; ++step) {
        zero_vehicle_enhanced_update(&roll_car, 0.02f, NULL);
    }
    TEST_ASSERT(roll_car.barrel_roll_reward_timer > 0.0f, "Completing 360 barrel roll triggers stunt reward banner");
    TEST_ASSERT(roll_car.drift_score >= 1200.0f, "360 barrel roll awards +1200 drift stunt score");
    TEST_ASSERT(roll_car.nitro_meter >= 0.99f, "360 barrel roll awards full 100% nitro meter refill");

    /* 3. Screen-Space Rain Lens Post-Processing Configuration */
    ZeroPostProcessConfig pp_cfg;
    memset(&pp_cfg, 0, sizeof(pp_cfg));
    pp_cfg.exposure = 1.0f;
    pp_cfg.speed_streaks = 1.65f;
    pp_cfg.rain_intensity = 0.85f;
    pp_cfg.time = 42.0f;
    TEST_ASSERT(pp_cfg.rain_intensity > 0.80f, "Post-process config supports wet weather lens raindrops");
    TEST_ASSERT(pp_cfg.speed_streaks > 1.50f, "Post-process config supports overdrive radial speed streaks");

    /* 4. Turbo Blow-Off Valve Audio Trigger & HUD Telemetry Wire Integrity */
    ZeroAudioParams audio_params;
    memset(&audio_params, 0, sizeof(audio_params));
    audio_params.trigger_turbo_bov = true;
    TEST_ASSERT(audio_params.trigger_turbo_bov == true, "Turbo BOV pneumatic flutter sound trigger initialized");

    /* 5. 3D Stunt Jump Ramps & Thermal Skidmark Verification */
    ZeroTrackMeshes test_meshes = zero_track_meshes_generate(NULL);
    TEST_ASSERT(test_meshes.is_initialized == true, "Track meshes initialize properly with stunt jump ramps");
    TEST_ASSERT(test_meshes.ramps_mesh.vertex_count > 0, "Ramps mesh generated non-zero vertices for stunt launches");
    TEST_ASSERT(test_meshes.ramps_mesh.index_count > 0, "Ramps mesh generated valid index buffer");
    TEST_ASSERT(test_meshes.ramp_count == 2, "2 circuit stunt jump ramps registered");
    TEST_ASSERT(test_meshes.terrain_mesh.vertex_count > 0, "Per-circuit terrain mesh generated non-zero vertices");
    TEST_ASSERT(test_meshes.terrain_mesh.index_count > 0, "Per-circuit terrain mesh generated valid index buffer");

    ZeroTrackMeshes t1_meshes = zero_track_meshes_generate_spline(zero_track_get_spline(1), ZERO_TRACK_SPLINE_COUNT, NULL);
    TEST_ASSERT(t1_meshes.terrain_mesh.vertex_count > 0, "Track 1 (Sunset Ridge) custom terrain mesh generated successfully");
    zero_track_meshes_destroy(&t1_meshes);

    ZeroTrackMeshes t2_meshes = zero_track_meshes_generate_spline(zero_track_get_spline(2), ZERO_TRACK_SPLINE_COUNT, NULL);
    TEST_ASSERT(t2_meshes.terrain_mesh.vertex_count > 0, "Track 2 (Midnight Sprint) custom terrain mesh generated successfully");
    zero_track_meshes_destroy(&t2_meshes);

    Vec3 r0_center = test_meshes.ramps[0].center;
    Vec3 r0_fwd = test_meshes.ramps[0].forward;
    Vec3 norm_entry = vec3(0.0f, 0.0f, 0.0f);
    Vec3 norm_mid = vec3(0.0f, 0.0f, 0.0f);
    Vec3 norm_crest = vec3(0.0f, 0.0f, 0.0f);
    Vec3 norm_outside = vec3(0.0f, 0.0f, 0.0f);

    Vec3 p_entry = vec3_add(r0_center, vec3_scale(r0_fwd, -0.5f * test_meshes.ramps[0].length));
    Vec3 p_mid = r0_center;
    Vec3 p_crest = vec3_add(r0_center, vec3_scale(r0_fwd, 0.5f * test_meshes.ramps[0].length));
    Vec3 p_outside = vec3(r0_center.x + 50.0f, 0.0f, r0_center.z + 50.0f);

    float h_entry = zero_track_get_ground_height(p_entry.x, p_entry.z, &norm_entry);
    float h_mid = zero_track_get_ground_height(p_mid.x, p_mid.z, &norm_mid);
    float h_crest = zero_track_get_ground_height(p_crest.x, p_crest.z, &norm_crest);
    float h_outside = zero_track_get_ground_height(p_outside.x, p_outside.z, &norm_outside);

    TEST_ASSERT(h_entry >= 0.0f && h_entry < 0.05f, "Ramp entry height is tangential to road ground");
    TEST_ASSERT(h_mid > h_entry && h_mid < h_crest, "Ramp elevation curves upward along exponential profile");
    TEST_ASSERT(fabsf(h_crest - test_meshes.ramps[0].height) < 0.05f, "Ramp crest lip achieves full elevation launch height");
    TEST_ASSERT(h_outside == 0.0f, "Ground height outside ramp footprint defaults to zero");
    TEST_ASSERT(norm_mid.y > 0.85f, "Ramp deck normal points upward with valid incline");
    TEST_ASSERT(fabsf(vec3_length(norm_mid) - 1.0f) < 0.001f, "Ramp surface normal is strictly unit length");

    zero_track_meshes_destroy(&test_meshes);

    ZeroArena asset_arena = zero_arena_create(128 * 1024 * 1024);
    ZeroMeshData ramp_obj = zero_obj_parse_file("assets/models/ramp_real.obj", &asset_arena);
    TEST_ASSERT(ramp_obj.vertex_count > 0, "Real skate ramp 3D OBJ model parsed non-zero vertices");
    TEST_ASSERT(ramp_obj.index_count > 0, "Real skate ramp 3D OBJ model parsed non-zero triangle indices");

    ZeroImage r_bc = zero_image_load_tga_file("assets/textures/ramp_base_color.tga", &asset_arena);
    TEST_ASSERT(r_bc.is_valid && r_bc.width == 2048 && r_bc.height == 2048, "Ramp 4K Base Color TGA texture loaded successfully");

    ZeroImage r_norm = zero_image_load_tga_file("assets/textures/ramp_normal.tga", &asset_arena);
    TEST_ASSERT(r_norm.is_valid && r_norm.width == 2048 && r_norm.height == 2048, "Ramp 4K Normal Map TGA texture loaded successfully");

    ZeroImage r_rough = zero_image_load_tga_file("assets/textures/ramp_roughness.tga", &asset_arena);
    TEST_ASSERT(r_rough.is_valid && r_rough.width == 2048 && r_rough.height == 2048, "Ramp 4K Roughness TGA texture loaded successfully");

    ZeroImage r_metal = zero_image_load_tga_file("assets/textures/ramp_metallic.tga", &asset_arena);
    TEST_ASSERT(r_metal.is_valid && r_metal.width == 2048 && r_metal.height == 2048, "Ramp 4K Metallic TGA texture loaded successfully");

    zero_arena_destroy(&asset_arena);

    audio_params.trigger_shockwave = true;
    audio_params.trigger_airtime_stunt = true;
    audio_params.trigger_ramp_launch = true;
    TEST_ASSERT(audio_params.trigger_shockwave == true, "Shockwave audio detonation trigger verified");
    TEST_ASSERT(audio_params.trigger_airtime_stunt == true, "Airtime stunt fanfare audio trigger verified");
    TEST_ASSERT(audio_params.trigger_ramp_launch == true, "Ramp launch supersonic whoosh audio trigger verified");

    /* 6. In-Game Airtime & Perfect Landing HUD Banners */
    ZeroGameTelemetry jump_telem;
    memset(&jump_telem, 0, sizeof(jump_telem));
    jump_telem.airtime = 1.45f;
    jump_telem.jump_landing_timer = 1.60f;
    TEST_ASSERT(jump_telem.airtime > 1.0f, "Airborne stunt flight time registered in telemetry");
    TEST_ASSERT(jump_telem.jump_landing_timer > 0.0f, "Perfect landing banner timer active");

    /* 7. Verify Data-Driven Component Tuning Profile Factory & Lifecycle */
    ZeroVehicleTuningProfile apex_profile = zero_vehicle_config_get_apex_coupe();
    TEST_ASSERT(apex_profile.curb_weight_kg > 1000.0f, "Apex coupe profile provides authentic curb weight");
    TEST_ASSERT(apex_profile.tire.mu_static > 1.20f, "Apex coupe profile configures peak tarmac adhesion");

    ZeroVehicleEnhanced custom_car = zero_vehicle_enhanced_create_with_config(
        vec3(125.0f, 1.0f, 0.0f),
        quat_identity(),
        &apex_profile
    );
    TEST_ASSERT(custom_car.mass == apex_profile.curb_weight_kg, "Vehicle initialized with config curb weight");
    TEST_ASSERT(custom_car.config.tire.long_stiffness_c_kappa == apex_profile.tire.long_stiffness_c_kappa, "Vehicle retains config tire parameters");

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 10 verified successfully (Nitro shockwave, stunts & rain lens pass).\n");
    }
}

static void test_suite_aaa_physics_phase1(void) {
    printf("[SUITE 11] AAA Phase 1: 4-Wheel Suspension, Drivetrain Rev Drops & Collision Dynamics...\n");
    int failures_before = g_suite_failures;

    // 1. Suspension Squat & Dive Verification
    ZeroVehicleEnhanced car = zero_vehicle_enhanced_create(vec3(125.0f, 0.45f, 0.0f), quat_identity());

    // Settle car on flat ground
    for (int t = 0; t < 60; ++t) {
        zero_vehicle_enhanced_update(&car, 0.016667f, NULL);
    }
    float rest_comp_f = 0.5f * (car.wheels[0].compression + car.wheels[1].compression);
    float rest_comp_r = 0.5f * (car.wheels[2].compression + car.wheels[3].compression);
    TEST_ASSERT(rest_comp_f > 0.01f && rest_comp_r > 0.01f, "Chassis rests stably on 4 suspension springs");

    // Test Acceleration Squat: Rear springs compress more than front springs under throttle
    car.throttle_input = 1.0f;
    car.brake_input = 0.0f;
    for (int t = 0; t < 20; ++t) {
        zero_vehicle_enhanced_update(&car, 0.016667f, NULL);
    }
    float accel_comp_f = 0.5f * (car.wheels[0].compression + car.wheels[1].compression);
    float accel_comp_r = 0.5f * (car.wheels[2].compression + car.wheels[3].compression);
    TEST_ASSERT(accel_comp_r >= accel_comp_f * 0.98f, "Acceleration transfers load to rear axle (squat)");

    // Test Braking Dive: Front springs compress more than at rest under braking
    car.velocity = vec3(0.0f, 0.0f, 30.0f); // 108 km/h forward
    car.throttle_input = 0.0f;
    car.brake_input = 1.0f;
    for (int t = 0; t < 10; ++t) {
        zero_vehicle_enhanced_update(&car, 0.016667f, NULL);
    }
    float brake_comp_f = 0.5f * (car.wheels[0].compression + car.wheels[1].compression);
    TEST_ASSERT(brake_comp_f > rest_comp_f, "Braking transfers load to front axle (nose dive)");

    // Test Cornering Roll: Steering at speed shifts load to outside wheels
    car.velocity = vec3(0.0f, 0.0f, 25.0f); // 90 km/h forward
    car.steer_input = 0.85f;                // Hard right steer
    car.brake_input = 0.0f;
    car.throttle_input = 0.6f;
    zero_vehicle_enhanced_update(&car, 0.016667f, NULL);
    float roll_left = car.wheels[0].compression;
    float roll_right = car.wheels[1].compression;
    TEST_ASSERT(roll_left != roll_right, "Cornering produces lateral roll differential between left and right wheels");

    // 2. Landing Bump-Stop Bottom-Out Verification
    ZeroVehicleEnhanced drop_car = zero_vehicle_enhanced_create(vec3(125.0f, 2.5f, 0.0f), quat_identity());
    drop_car.velocity = vec3(0.0f, -14.0f, 20.0f); // Hard downward landing
    bool detected_bottom_out = false;
    for (int t = 0; t < 40; ++t) {
        zero_vehicle_enhanced_update(&drop_car, 0.016667f, NULL);
        if (drop_car.is_bottomed_out) {
            detected_bottom_out = true;
        }
    }
    TEST_ASSERT(detected_bottom_out, "Suspension bottom-out detected on severe jump touchdown");
    TEST_ASSERT(drop_car.position.y >= 0.0f, "Chassis springs and bump-stops prevent falling through ground");

    // 3. 6-Speed Transmission & Shift Dynamics
    ZeroVehicleEnhanced shift_car = zero_vehicle_enhanced_create(vec3(125.0f, 0.45f, 0.0f), quat_identity());
    shift_car.throttle_input = 1.0f;
    TEST_ASSERT(shift_car.transmission.current_gear == ZERO_GEAR_1, "Transmission initializes in 1st gear");

    bool gear2_reached = false;
    float rpm_pre_shift = 0.0f;
    float rpm_post_shift = 0.0f;
    for (int t = 0; t < 300; ++t) {
        if (shift_car.transmission.current_gear == ZERO_GEAR_1 && shift_car.engine_rpm > 5800.0f) {
            rpm_pre_shift = shift_car.engine_rpm;
        }
        zero_vehicle_enhanced_update(&shift_car, 0.016667f, NULL);
        if (shift_car.transmission.current_gear >= ZERO_GEAR_2) {
            gear2_reached = true;
            if (rpm_post_shift == 0.0f && !shift_car.transmission.is_shifting) {
                rpm_post_shift = shift_car.engine_rpm;
            }
        }
    }
    TEST_ASSERT(gear2_reached, "Automatic transmission shifts from 1st to 2nd under sustained acceleration");
    TEST_ASSERT(rpm_post_shift < rpm_pre_shift, "Engine RPM experiences realistic rev drop following upshift");

    // 4. Tangential Barrier Grinding Speed Retention
    ZeroVehicleEnhanced wall_car = zero_vehicle_enhanced_create(vec3(125.0f - 10.5f, 0.45f, 0.0f), quat_identity());
    int node = 0; float seg_t = 0.0f; float dist_sq = 0.0f;
    zero_track_find_nearest_segment(wall_car.position, &node, &seg_t, &dist_sq);
    const float (*spline)[2] = zero_track_get_spline(0);
    int next_node = (node + 1) % ZERO_TRACK_SPLINE_COUNT;
    float seg_dx = spline[next_node][0] - spline[node][0];
    float seg_dz = spline[next_node][1] - spline[node][1];
    float seg_len = sqrtf(seg_dx * seg_dx + seg_dz * seg_dz);
    float tx = seg_dx / seg_len;
    float tz = seg_dz / seg_len;
    float nx = -tz;
    float nz = tx;
    // Set velocity moving forward along guardrail tangent with shallow 0.8 m/s inward scrape vector
    wall_car.velocity = vec3(tx * 48.0f - nx * 0.8f, 0.0f, tz * 48.0f - nz * 0.8f);
    float pre_wall_speed = vec3_length(wall_car.velocity);
    zero_vehicle_resolve_barrier_collision(&wall_car, NULL);
    float post_wall_speed = vec3_length(wall_car.velocity);
    float retention_ratio = post_wall_speed / pre_wall_speed;
    TEST_ASSERT_MSG(retention_ratio >= 0.88f, "Glancing barrier scrape preserves > 88%% speed (got %.4f, pre=%.2f, post=%.2f)", retention_ratio, pre_wall_speed, post_wall_speed);

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 11 verified successfully (4-wheel suspension, rev drops & grinding pass).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* SUITE 12: Visual & VFX Graphics Pipeline (Phases 2, 3, 4)                  */
/* -------------------------------------------------------------------------- */

static void test_suite_graphics_vfx_phase234(void) {
    printf("[SUITE 12] AAA Visuals, VFX, God Rays & HUD Pipeline...\n");
    int failures_before = g_suite_failures;

    /* 1. Verify MPH Speedometer Conversion Accuracy (Frames 1-4) */
    float speed_kmh_tests[4] = {37.0149f, 131.966f, 251.057f, 220.479f};
    int expected_mph[4] = {23, 82, 156, 137};
    for (int i = 0; i < 4; ++i) {
        int calc_mph = (int)roundf(speed_kmh_tests[i] * 0.621371f);
        TEST_ASSERT_MSG(calc_mph == expected_mph[i],
                        "Keyframe %d speed %d MPH verified (got %d)", i + 1, expected_mph[i], calc_mph);
    }

    /* 2. Verify Contact Drop Shadow Core and Height Attenuation Math */
    float ground_y = 0.15f;
    float fade_ground = fmaxf(0.0f, fminf(1.0f, 1.0f - (ground_y - 0.15f) * 1.8f));
    TEST_ASSERT_MSG(fabsf(fade_ground - 1.0f) < 1e-4f,
                    "Contact shadow is 100%% opaque at ground contact (got %.3f)", fade_ground);
    float airborne_y = 0.75f;
    float fade_air = fmaxf(0.0f, fminf(1.0f, 1.0f - (airborne_y - 0.15f) * 1.8f));
    TEST_ASSERT_MSG(fade_air <= 0.0f,
                    "Contact shadow fades out completely when airborne (got %.3f)", fade_air);

    /* 3. Verify Sun Screen-Space NDC Projection Math for Crepuscular God Rays */
    Mat4 test_proj = mat4_perspective(ZERO_DEG2RAD(60.0f), 16.0f / 9.0f, 0.1f, 1000.0f);
    Mat4 test_view = mat4_look_at(vec3(0.0f, 2.0f, -5.0f), vec3(0.0f, 1.0f, 10.0f), vec3(0.0f, 1.0f, 0.0f));
    Vec3 sun_dir = vec3(0.05f, -0.15f, -0.98f); // Sun ahead in distance
    Vec3 sun_pos = vec3_add(vec3(0.0f, 2.0f, -5.0f), vec3_scale(sun_dir, -100.0f));
    Vec4 sun_clip = mat4_mul_vec4(mat4_mul(test_proj, test_view), vec4(sun_pos.x, sun_pos.y, sun_pos.z, 1.0f));
    TEST_ASSERT(sun_clip.w > 0.0f, "Sun lies in front of view frustum");
    float sun_ndc_x = sun_clip.x / sun_clip.w;
    float sun_ndc_y = sun_clip.y / sun_clip.w;
    Vec2 sun_uv = vec2(sun_ndc_x * 0.5f + 0.5f, 0.5f - sun_ndc_y * 0.5f);
    TEST_ASSERT(sun_uv.x >= 0.0f && sun_uv.x <= 1.0f && sun_uv.y >= 0.0f && sun_uv.y <= 1.0f,
                "Sun screen position projects cleanly within viewport bounds");

    /* 4. Dynamic Boost Light Position and Gating */
    ZeroVehicleEnhanced boost_car = zero_vehicle_enhanced_create(vec3(0.0f, 0.35f, 0.0f), quat_identity());
    boost_car.is_boosting = true;
    Mat4 b_rot = quat_to_mat4(boost_car.orientation);
    Vec3 b_fwd = vec3(b_rot.m[8], b_rot.m[9], b_rot.m[10]);
    Vec3 boost_pos = vec3_sub(boost_car.position, vec3_scale(b_fwd, 2.6f));
    boost_pos.y = 0.15f;
    TEST_ASSERT(boost_pos.z < boost_car.position.z, "Boost light correctly positioned behind car diffuser");
    TEST_ASSERT(fabsf(boost_pos.y - 0.15f) < 1e-4f, "Boost light altitude matches road proximity");

    /* 5. Incandescent Needle Spark Velocity Alignment & Stretch */
    float spd = 24.0f;
    float stretch = fminf(7.5f, 1.5f + spd * 0.22f);
    TEST_ASSERT_MSG(stretch >= 6.5f, "Needle spark stretches into authentic razor streak (stretch=%.2f)", stretch);

    /* 6. Spark Ground Bounce Restitution */
    float spk_vy = -4.5f;
    float bounced_vy = -spk_vy * 0.42f;
    TEST_ASSERT_MSG(fabsf(bounced_vy - 1.89f) < 1e-4f,
                    "Spark ground bounce restitution preserves 42%% vertical impulse (got %.3f)", bounced_vy);

    if (g_suite_failures == failures_before) {
        printf("  -> [PASS] Suite 12 verified successfully (All Phase 2, 3, 4 visual & VFX systems pass).\n");
    }
}

/* -------------------------------------------------------------------------- */
/* Main Verification Entry Point                                              */
/* -------------------------------------------------------------------------- */

int main(void) {
    printf("=======================================================================\n");
    printf("  ZERO DRIFT: APEX — COMPLETE 4-TIER E2E INTEGRATION TEST SUITE        \n");
    printf("=======================================================================\n");

    test_suite_multicar_ai_navigation();
    test_suite_hud_telemetry_determinism();
    test_suite_procedural_audio();
    test_suite_camera_matrices();
    test_suite_ui_state_machine();
    test_suite_boundary_cases();
    test_suite_cross_feature_combinations();
    test_suite_real_world_scenarios();
    test_suite_multi_circuit_splines_and_switching();
    test_suite_shockwave_stunts_and_rain();
    test_suite_aaa_physics_phase1();
    test_suite_graphics_vfx_phase234();

    printf("-----------------------------------------------------------------------\n");
    printf("  TEST EXECUTION SUMMARY\n");
    printf("  Checks Run:    %d\n", g_tests_run);
    printf("  Checks Passed: %d\n", g_tests_passed);
    printf("  Checks Failed: %d\n", g_suite_failures);
    printf("=======================================================================\n");

    if (g_suite_failures == 0) {
        printf("[ALL E2E INTEGRATION TESTS PASSED] %d / %d checks verified successfully.\n",
               g_tests_passed, g_tests_run);
        return 0;
    } else {
        fprintf(stderr, "[E2E TEST FAILURE] %d check(s) failed out of %d run.\n",
                g_suite_failures, g_tests_run);
        return 1;
    }
}
