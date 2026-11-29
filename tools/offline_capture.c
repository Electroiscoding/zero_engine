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

extern void glClearColor(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
extern void glClear(GLbitfield mask);
extern void glEnable(GLenum cap);
extern void glDisable(GLenum cap);
extern void glBlendFunc(GLenum sfactor, GLenum dfactor);
extern void glDepthMask(GLboolean flag);
extern void glViewport(GLint x, GLint y, GLsizei w, GLsizei h);
extern GLenum glGetError(void);
extern void glReadPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void *pixels);

static void save_ppm(const char *path, uint8_t *pixels, int w, int h) {
    FILE *fp = fopen(path, "wb");
    if (!fp) return;
    fprintf(fp, "P6\n%d %d\n255\n", w, h);
    for (int y = h - 1; y >= 0; --y) {
        fwrite(&pixels[y * w * 3], 1, w * 3, fp);
    }
    fclose(fp);
}

// We can compile and run this
int main(int argc, char **argv) {
    int frame_num = 1;
    if (argc > 1) frame_num = atoi(argv[1]);

    ZeroPlatformConfig cfg = {
        .title = "OFFLINE CAPTURE",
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

    // Initialize UI
    ZeroGameUI gui;
    zero_game_ui_init(&gui);
    gui.state = ZERO_STATE_RACING;

    ZeroGameTelemetry telem;
    memset(&telem, 0, sizeof(telem));
    telem.total_laps = 3;
    telem.current_lap = 1;
    telem.race_position = 1;
    telem.ai_teach_laps = 13;

    if (frame_num == 1) {
        // Frame 1: Cruising
        telem.speed_kmh = 37.0f; // 23 MPH
        telem.engine_rpm = 2300.0f;
        telem.gear = 2;
        telem.current_lap_time = 0.023f;
        telem.nitro_meter = 0.85f;
    } else if (frame_num == 2) {
        // Frame 2: Cornering Drift
        telem.speed_kmh = 132.0f; // 82 MPH
        telem.engine_rpm = 5800.0f;
        telem.gear = 3;
        telem.current_lap_time = 8.520f;
        telem.is_drifting = true;
        telem.drift_angle = 180.0f;
        telem.drift_score = 812.0f;
        telem.nitro_meter = 0.85f;
    } else if (frame_num == 3) {
        // Frame 3: Boosting
        telem.speed_kmh = 251.0f; // 156 MPH
        telem.engine_rpm = 7400.0f;
        telem.gear = 5;
        telem.current_lap_time = 10.840f;
        telem.is_boosting = true;
        telem.nitro_meter = 0.95f;
    } else if (frame_num == 4) {
        // Frame 4: Ramp Landing
        telem.speed_kmh = 220.0f; // 137 MPH
        telem.engine_rpm = 6800.0f;
        telem.gear = 4;
        telem.current_lap_time = 12.820f;
        telem.jump_landing_timer = 2.0f;
        telem.nitro_meter = 0.85f;
    }

    glViewport(0, 0, 1280, 720);
    glClearColor(0.02f, 0.03f, 0.05f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    zero_game_ui_render(&gui, &telem, 1280.0f, 720.0f, 0, 0, false, 0.016f);

    uint8_t *pixels = malloc(1280 * 720 * 3);
    glReadPixels(0, 0, 1280, 720, GL_RGB, GL_UNSIGNED_BYTE, pixels);

    char path[256];
    snprintf(path, sizeof(path), "/home/soham/.gemini/antigravity/brain/a8cd4e62-196b-4e5e-9f0f-181a08fcd819/scratch/hud_frame%d.ppm", frame_num);
    save_ppm(path, pixels, 1280, 720);
    printf("Saved HUD frame to %s\n", path);

    free(pixels);
    zero_ui_shutdown(&gui.ui);
    zero_arena_destroy(&arena);
    zero_platform_shutdown(&platform);
    return 0;
}
