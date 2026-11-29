#include "zero_race_ui.h"
#include "zero_track_spline.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* --------------------------------------------------------------------------
 * Static Catalogs: Cars & Tracks
 * -------------------------------------------------------------------------- */

static const ZeroCarConfig s_car_catalog[4] = {
    {
        .name = "Apex GT",
        .tagline = "Balanced Grand Touring Specialist",
        .max_speed_kmh = 285.0f,
        .acceleration_rating = 0.85f,
        .handling_rating = 0.88f,
        .body_color = { 0.95f, 0.15f, 0.10f },
        .mass = 1250.0f,
        .engine_power = 580.0f
    },
    {
        .name = "Phantom R",
        .tagline = "High-Downforce Aero Interceptor",
        .max_speed_kmh = 310.0f,
        .acceleration_rating = 0.92f,
        .handling_rating = 0.78f,
        .body_color = { 0.12f, 0.16f, 0.28f },
        .mass = 1380.0f,
        .engine_power = 650.0f
    },
    {
        .name = "Drift King",
        .tagline = "Rear-Drive Slip-Angle Legend",
        .max_speed_kmh = 265.0f,
        .acceleration_rating = 0.80f,
        .handling_rating = 0.95f,
        .body_color = { 0.98f, 0.72f, 0.05f },
        .mass = 1180.0f,
        .engine_power = 520.0f
    },
    {
        .name = "Horizon Turbo",
        .tagline = "Twin-Turbo All-Wheel Beast",
        .max_speed_kmh = 325.0f,
        .acceleration_rating = 0.96f,
        .handling_rating = 0.82f,
        .body_color = { 0.05f, 0.82f, 0.78f },
        .mass = 1320.0f,
        .engine_power = 700.0f
    }
};

static const ZeroTrackConfig s_track_catalog[3] = {
    {
        .name = "Apex Grand Prix",
        .location = "Mount Apex Circuit",
        .lap_count = 3,
        .length_meters = 3420.0f,
        .time_of_day_hours = 14.5f
    },
    {
        .name = "Sunset Ridge",
        .location = "Pacific Coastline Highway",
        .lap_count = 2,
        .length_meters = 4150.0f,
        .time_of_day_hours = 18.0f
    },
    {
        .name = "Midnight Sprint",
        .location = "Neo-Tokyo Expressway",
        .lap_count = 4,
        .length_meters = 2880.0f,
        .time_of_day_hours = 23.5f
    }
};

int zero_game_ui_get_car_count(void) {
    return 4;
}

const ZeroCarConfig *zero_game_ui_get_car(int index) {
    if (index < 0 || index >= 4) return &s_car_catalog[0];
    return &s_car_catalog[index];
}

int zero_game_ui_get_track_count(void) {
    return 3;
}

const ZeroTrackConfig *zero_game_ui_get_track(int index) {
    if (index < 0 || index >= 3) return &s_track_catalog[0];
    return &s_track_catalog[index];
}

/* --------------------------------------------------------------------------
 * Navigation & State Accessors
 * -------------------------------------------------------------------------- */

void zero_game_ui_set_state(ZeroGameUI *gui, ZeroGameFlowState state) {
    if (!gui) return;
    gui->prev_state = gui->state;
    gui->state = state;
}

bool zero_game_ui_is_restart_requested(const ZeroGameUI *gui) {
    return gui ? gui->restart_requested : false;
}

void zero_game_ui_clear_restart_request(ZeroGameUI *gui) {
    if (gui) gui->restart_requested = false;
}

bool zero_game_ui_is_quit_requested(const ZeroGameUI *gui) {
    return gui ? gui->quit_requested : false;
}

void zero_game_ui_clear_quit_request(ZeroGameUI *gui) {
    if (gui) gui->quit_requested = false;
}

void zero_game_ui_set_podium_entry(ZeroGameUI *gui, int index, const char *driver,
                                   const char *car, float total_time, float best_lap, int pos) {
    if (!gui || index < 0 || index >= 4) return;
    if (driver) {
        snprintf(gui->podium[index].driver_name, sizeof(gui->podium[index].driver_name), "%s", driver);
    }
    if (car) {
        snprintf(gui->podium[index].car_name, sizeof(gui->podium[index].car_name), "%s", car);
    }
    gui->podium[index].total_time = total_time;
    gui->podium[index].best_lap = best_lap;
    gui->podium[index].finish_position = pos;
}

/* --------------------------------------------------------------------------
 * Internal Geometry & Drawing Helpers
 * -------------------------------------------------------------------------- */

static void push_colored_quad(ZeroUI *ui, Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, Vec4 color) {
    if (!ui || !ui->vertices || !ui->indices) return;
    if (ui->vertex_count + 4 > ZERO_UI_MAX_VERTS || ui->index_count + 6 > ZERO_UI_MAX_INDICES) return;

    uint32_t base = ui->vertex_count;
    Vec2 uv = vec2(0.0f, 0.0f);
    ui->vertices[base + 0] = (ZeroUIVertex){ p0, uv, color, 0.0f };
    ui->vertices[base + 1] = (ZeroUIVertex){ p1, uv, color, 0.0f };
    ui->vertices[base + 2] = (ZeroUIVertex){ p2, uv, color, 0.0f };
    ui->vertices[base + 3] = (ZeroUIVertex){ p3, uv, color, 0.0f };
    ui->vertex_count += 4;

    ui->indices[ui->index_count++] = base + 0;
    ui->indices[ui->index_count++] = base + 1;
    ui->indices[ui->index_count++] = base + 2;
    ui->indices[ui->index_count++] = base + 2;
    ui->indices[ui->index_count++] = base + 3;
    ui->indices[ui->index_count++] = base + 0;
}

static void format_lap_time(float seconds, char *buf, size_t size) {
    if (seconds < 0.0f) seconds = 0.0f;
    int minutes = (int)(seconds / 60.0f);
    float rem = seconds - (float)(minutes * 60);
    int sec = (int)rem;
    int ms = (int)((rem - (float)sec) * 1000.0f);
    if (ms > 999) ms = 999;
    snprintf(buf, size, "%02d:%02d.%03d", minutes, sec, ms);
}

static void sample_spline_point(const float spline[][2], int count, float t, float *out_x, float *out_z) {
    if (count <= 0) {
        *out_x = 0.0f; *out_z = 0.0f;
        return;
    }
    if (count == 1) {
        *out_x = spline[0][0]; *out_z = spline[0][1];
        return;
    }

    float idx_f = t;
    if (idx_f <= 1.0001f && idx_f >= 0.0f) {
        idx_f = t * (float)count;
    }
    while (idx_f < 0.0f) idx_f += (float)count;
    while (idx_f >= (float)count) idx_f -= (float)count;

    int i0 = (int)floorf(idx_f);
    if (i0 < 0) i0 = 0;
    if (i0 >= count) i0 = count - 1;
    int i1 = (i0 + 1) % count;
    float frac = idx_f - floorf(idx_f);

    *out_x = spline[i0][0] + (spline[i1][0] - spline[i0][0]) * frac;
    *out_z = spline[i0][1] + (spline[i1][1] - spline[i0][1]) * frac;
}

/* --------------------------------------------------------------------------
 * Procedural Widgets: Arc Gauge, Segmented Bar, Track Radar
 * -------------------------------------------------------------------------- */

void zero_ui_draw_arc_gauge(ZeroUI *ui, float center_x, float center_y, float radius,
                            float start_angle_rad, float end_angle_rad,
                            float value_pct, Vec4 bar_color, Vec4 bg_color, float thickness) {
    if (!ui || radius <= 0.0f || thickness <= 0.0f) return;
    if (value_pct < 0.0f) value_pct = 0.0f;
    if (value_pct > 1.0f) value_pct = 1.0f;

    float r_in = radius - thickness * 0.5f;
    if (r_in < 1.0f) r_in = 1.0f;
    float r_out = radius + thickness * 0.5f;

    const int SEGMENTS = 48;
    float total_arc = end_angle_rad - start_angle_rad;

    /* Background Arc */
    if (bg_color.w > 0.001f) {
        for (int i = 0; i < SEGMENTS; ++i) {
            float a0 = start_angle_rad + total_arc * ((float)i / (float)SEGMENTS);
            float a1 = start_angle_rad + total_arc * ((float)(i + 1) / (float)SEGMENTS);

            Vec2 p0 = vec2(center_x + cosf(a0) * r_in, center_y + sinf(a0) * r_in);
            Vec2 p1 = vec2(center_x + cosf(a0) * r_out, center_y + sinf(a0) * r_out);
            Vec2 p2 = vec2(center_x + cosf(a1) * r_out, center_y + sinf(a1) * r_out);
            Vec2 p3 = vec2(center_x + cosf(a1) * r_in, center_y + sinf(a1) * r_in);

            push_colored_quad(ui, p0, p1, p2, p3, bg_color);
        }
    }

    /* Active Value Arc */
    if (value_pct > 0.001f && bar_color.w > 0.001f) {
        int active_segs = (int)ceilf((float)SEGMENTS * value_pct);
        if (active_segs > SEGMENTS) active_segs = SEGMENTS;

        for (int i = 0; i < active_segs; ++i) {
            float f0 = (float)i / (float)SEGMENTS;
            float f1 = (float)(i + 1) / (float)SEGMENTS;
            if (f1 > value_pct) f1 = value_pct;
            if (f1 <= f0) break;

            float a0 = start_angle_rad + total_arc * f0;
            float a1 = start_angle_rad + total_arc * f1;

            Vec2 p0 = vec2(center_x + cosf(a0) * r_in, center_y + sinf(a0) * r_in);
            Vec2 p1 = vec2(center_x + cosf(a0) * r_out, center_y + sinf(a0) * r_out);
            Vec2 p2 = vec2(center_x + cosf(a1) * r_out, center_y + sinf(a1) * r_out);
            Vec2 p3 = vec2(center_x + cosf(a1) * r_in, center_y + sinf(a1) * r_in);

            push_colored_quad(ui, p0, p1, p2, p3, bar_color);
        }

        /* Dynamic needle indicator quad */
        float needle_angle = start_angle_rad + total_arc * value_pct;
        float nx = cosf(needle_angle);
        float ny = sinf(needle_angle);
        float px = -ny * 1.5f;
        float py = nx * 1.5f;
        Vec2 n0 = vec2(center_x + px, center_y + py);
        Vec2 n1 = vec2(center_x - px, center_y - py);
        Vec2 n2 = vec2(center_x + nx * (r_out + 2.0f) - px, center_y + ny * (r_out + 2.0f) - py);
        Vec2 n3 = vec2(center_x + nx * (r_out + 2.0f) + px, center_y + ny * (r_out + 2.0f) + py);
        Vec4 needle_col = (value_pct >= 0.78f) ? vec4(1.0f, 0.22f, 0.15f, 1.0f) : vec4(1.0f, 1.0f, 1.0f, 0.95f);
        push_colored_quad(ui, n0, n1, n2, n3, needle_col);
    }
}

void zero_ui_draw_segmented_bar(ZeroUI *ui, float x, float y, float w, float h,
                                int num_segments, float value_pct,
                                Vec4 active_color, Vec4 inactive_color, Vec4 redline_color) {
    if (!ui || num_segments <= 0 || w <= 0.0f || h <= 0.0f) return;
    if (value_pct < 0.0f) value_pct = 0.0f;
    if (value_pct > 1.0f) value_pct = 1.0f;

    float gap = (w / (float)num_segments > 5.0f) ? 2.0f : 1.0f;
    float total_gap = gap * (float)(num_segments - 1);
    float seg_w = (w - total_gap) / (float)num_segments;
    if (seg_w < 1.0f) seg_w = 1.0f;

    float filled = value_pct * (float)num_segments;
    int redline_start = (int)floorf((float)num_segments * 0.75f);

    for (int i = 0; i < num_segments; ++i) {
        float sx = x + (float)i * (seg_w + gap);
        Vec4 col;
        if ((float)i + 0.5f <= filled) {
            col = (i >= redline_start) ? redline_color : active_color;
        } else {
            col = inactive_color;
        }
        zero_ui_draw_rect(ui, sx, y, seg_w, h, col);
    }
}

void zero_ui_draw_track_radar(ZeroUI *ui, float x, float y, float w, float h,
                              const float spline[][2], int point_count,
                              float player_t, const float ai_t[3]) {
    if (!ui || w <= 10.0f || h <= 10.0f || !spline || point_count < 2) return;

    /* Radar background panel */
    zero_ui_draw_rect(ui, x, y, w, h, vec4(0.08f, 0.10f, 0.14f, 0.88f));
    zero_ui_draw_rect_outline(ui, x, y, w, h, vec4(0.25f, 0.30f, 0.42f, 0.90f), 1.0f);
    zero_ui_draw_text(ui, x + 6.0f, y + 4.0f, "CIRCUIT RADAR", vec4(0.70f, 0.75f, 0.85f, 0.90f), 0.70f);

    /* Find bounding box */
    float min_x = spline[0][0], max_x = spline[0][0];
    float min_z = spline[0][1], max_z = spline[0][1];
    for (int i = 1; i < point_count; ++i) {
        if (spline[i][0] < min_x) min_x = spline[i][0];
        if (spline[i][0] > max_x) max_x = spline[i][0];
        if (spline[i][1] < min_z) min_z = spline[i][1];
        if (spline[i][1] > max_z) max_z = spline[i][1];
    }

    float track_w = max_x - min_x;
    float track_h = max_z - min_z;
    if (track_w < 1.0f) track_w = 1.0f;
    if (track_h < 1.0f) track_h = 1.0f;

    float center_tx = (min_x + max_x) * 0.5f;
    float center_tz = (min_z + max_z) * 0.5f;

    float pad = 12.0f;
    float top_pad = 18.0f;
    float avail_w = w - 2.0f * pad;
    float avail_h = h - pad - top_pad;
    if (avail_w < 1.0f) avail_w = 1.0f;
    if (avail_h < 1.0f) avail_h = 1.0f;

    float scale_x = avail_w / track_w;
    float scale_z = avail_h / track_h;
    float scale = (scale_x < scale_z) ? scale_x : scale_z;

    float radar_cx = x + w * 0.5f;
    float radar_cy = y + top_pad + avail_h * 0.5f;

    /* Draw track outline segments */
    Vec4 line_col = vec4(0.38f, 0.44f, 0.55f, 0.85f);
    for (int i = 0; i < point_count; ++i) {
        int next = (i + 1) % point_count;
        float p0x = radar_cx + (spline[i][0] - center_tx) * scale;
        float p0y = radar_cy + (spline[i][1] - center_tz) * scale;
        float p1x = radar_cx + (spline[next][0] - center_tx) * scale;
        float p1y = radar_cy + (spline[next][1] - center_tz) * scale;

        float dx = p1x - p0x;
        float dy = p1y - p0y;
        float len = sqrtf(dx * dx + dy * dy);
        if (len > 0.001f) {
            float nx = -dy / len * 1.0f;
            float ny = dx / len * 1.0f;
            Vec2 q0 = vec2(p0x + nx, p0y + ny);
            Vec2 q1 = vec2(p1x + nx, p1y + ny);
            Vec2 q2 = vec2(p1x - nx, p1y - ny);
            Vec2 q3 = vec2(p0x - nx, p0y - ny);
            push_colored_quad(ui, q0, q1, q2, q3, line_col);
        }
    }

    /* Start / finish line marker */
    float s0x = radar_cx + (spline[0][0] - center_tx) * scale;
    float s0y = radar_cy + (spline[0][1] - center_tz) * scale;
    zero_ui_draw_rect(ui, s0x - 2.0f, s0y - 2.0f, 5.0f, 5.0f, vec4(1.0f, 1.0f, 1.0f, 0.95f));

    /* Draw AI cars */
    if (ai_t) {
        for (int k = 0; k < 3; ++k) {
            float ax, az;
            sample_spline_point(spline, point_count, ai_t[k], &ax, &az);
            float sx = radar_cx + (ax - center_tx) * scale;
            float sy = radar_cy + (az - center_tz) * scale;
            zero_ui_draw_rect(ui, sx - 2.5f, sy - 2.5f, 5.0f, 5.0f, vec4(1.0f, 0.28f, 0.22f, 1.0f));
        }
    }

    /* Draw Player car */
    float px, pz;
    sample_spline_point(spline, point_count, player_t, &px, &pz);
    float psx = radar_cx + (px - center_tx) * scale;
    float psy = radar_cy + (pz - center_tz) * scale;
    zero_ui_draw_rect(ui, psx - 4.0f, psy - 4.0f, 8.0f, 8.0f, vec4(0.0f, 0.95f, 1.0f, 1.0f));
    zero_ui_draw_rect(ui, psx - 1.5f, psy - 1.5f, 3.0f, 3.0f, vec4(1.0f, 1.0f, 1.0f, 1.0f));
}

/* --------------------------------------------------------------------------
 * Lifecycle Implementation
 * -------------------------------------------------------------------------- */

bool zero_game_ui_init(ZeroGameUI *gui) {
    if (!gui) return false;
    memset(gui, 0, sizeof(*gui));

    if (!zero_ui_init(&gui->ui)) {
        return false;
    }

    gui->state = ZERO_STATE_MAIN_MENU;
    gui->prev_state = ZERO_STATE_MAIN_MENU;
    gui->selected_car_idx = 0;
    gui->selected_track_idx = 0;
    gui->countdown_timer = 3.0f;
    gui->prev_countdown_timer = 3.0f;
    gui->show_minimap = true;
    gui->active_camera_mode = 0;

    gui->audio_settings.master_volume = 0.85f;
    gui->audio_settings.engine_volume = 0.80f;
    gui->audio_settings.sfx_volume = 0.90f;
    gui->audio_settings.is_muted = false;

    /* Preset initial podium records */
    const char *default_drivers[4] = { "Player", "Apex AI 1", "Apex AI 2", "Apex AI 3" };
    const char *default_cars[4] = { "Apex GT", "Phantom R", "Drift King", "Horizon Turbo" };
    float default_totals[4] = { 246.320f, 248.150f, 251.840f, 255.400f };
    float default_bests[4] = { 81.420f, 82.010f, 83.150f, 84.620f };

    for (int i = 0; i < 4; ++i) {
        snprintf(gui->podium[i].driver_name, sizeof(gui->podium[i].driver_name), "%s", default_drivers[i]);
        snprintf(gui->podium[i].car_name, sizeof(gui->podium[i].car_name), "%s", default_cars[i]);
        gui->podium[i].total_time = default_totals[i];
        gui->podium[i].best_lap = default_bests[i];
        gui->podium[i].finish_position = i + 1;
    }

    snprintf(gui->player_name, sizeof(gui->player_name), "Pilot_1");
    snprintf(gui->room_code_input, sizeof(gui->room_code_input), "127.0.0.1");
    snprintf(gui->room_code_display, sizeof(gui->room_code_display), "APEX01");
    gui->room_code_cursor = 6;
    gui->is_hosting = false;
    gui->is_multiplayer = false;
    gui->player_slot = 0;
    gui->is_ready = false;
    gui->host_port = 27015;
    gui->selected_tod_idx = 0;   /* Daylight */
    gui->selected_laps_idx = 1;  /* 3 Laps */
    gui->selected_ai_count = 3;  /* 3 AI Opponents */
    gui->kick_requested_slot = -1;
    gui->toggle_slot_requested = -1;
    gui->was_kicked = false;
    memset(gui->kick_reason, 0, sizeof(gui->kick_reason));
    for (int s = 0; s < 4; ++s) {
        gui->slot_type[s] = 0;
    }

    return true;
}

void zero_game_ui_shutdown(ZeroGameUI *gui) {
    if (!gui) return;
    zero_ui_shutdown(&gui->ui);
    memset(gui, 0, sizeof(*gui));
}

/* --------------------------------------------------------------------------
 * Page Renderers
 * -------------------------------------------------------------------------- */

void zero_game_ui_render_main_menu(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Subtle backdrop tint */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.65f));

    /* Title banner */
    float title_y = screen_h * 0.16f;
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 210.0f, title_y,
                      "TENSOR: 1729", vec4(0.05f, 0.92f, 1.0f, 1.0f), 3.4f);
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 180.0f, title_y + 58.0f,
                      "THE GEOMETRY OF SPEED  *  RAMANUJAN KINETICS", vec4(1.0f, 0.82f, 0.15f, 0.95f), 1.05f);

    /* Menu panel & buttons */
    float btn_w = 260.0f;
    float btn_h = 38.0f;
    float btn_x = screen_w * 0.5f - btn_w * 0.5f;
    float start_y = title_y + 105.0f;
    float spacing = 46.0f;

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 0.0f, btn_w, btn_h, "START RACE")) {
        gui->menu_beep_triggered = true;
        gui->is_multiplayer = false;
        gui->restart_requested = true;
        gui->countdown_timer = 3.0f;
        gui->prev_countdown_timer = 3.0f;
        gui->state = ZERO_STATE_COUNTDOWN;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 1.0f, btn_w, btn_h, "ONLINE MULTIPLAYER")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_MAIN_MENU;
        gui->state = ZERO_STATE_MULTIPLAYER_MENU;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 2.0f, btn_w, btn_h, "CAR SELECTION")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_MAIN_MENU;
        gui->state = ZERO_STATE_CAR_SELECT;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 3.0f, btn_w, btn_h, "TRACK SELECTION")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_MAIN_MENU;
        gui->state = ZERO_STATE_TRACK_SELECT;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 4.0f, btn_w, btn_h, "SETTINGS")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_MAIN_MENU;
        gui->state = ZERO_STATE_SETTINGS;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 5.0f, btn_w, btn_h, "QUIT")) {
        gui->menu_beep_triggered = true;
        gui->quit_requested = true;
    }

    /* Selected configuration preview card */
    const ZeroCarConfig *car = zero_game_ui_get_car(gui->selected_car_idx);
    const ZeroTrackConfig *track = zero_game_ui_get_track(gui->selected_track_idx);

    float card_w = 420.0f;
    float card_h = 70.0f;
    float card_x = screen_w * 0.5f - card_w * 0.5f;
    float card_y = screen_h - card_h - 25.0f;

    zero_ui_draw_rect(&gui->ui, card_x, card_y, card_w, card_h, vec4(0.10f, 0.12f, 0.16f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, card_x, card_y, card_w, card_h, vec4(0.25f, 0.30f, 0.40f, 0.90f), 1.0f);

    char car_buf[80];
    snprintf(car_buf, sizeof(car_buf), "ACTIVE CAR: %s (%s)", car->name, car->tagline);
    zero_ui_draw_text(&gui->ui, card_x + 12.0f, card_y + 12.0f, car_buf, vec4(0.92f, 0.92f, 0.95f, 1.0f), 0.90f);

    char trk_buf[80];
    snprintf(trk_buf, sizeof(trk_buf), "CIRCUIT:    %s - %d Laps (%.0fm)", track->name, track->lap_count, track->length_meters);
    zero_ui_draw_text(&gui->ui, card_x + 12.0f, card_y + 38.0f, trk_buf, vec4(0.65f, 0.75f, 0.88f, 1.0f), 0.90f);
}

void zero_game_ui_render_car_select(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Backdrop */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.85f));

    /* Header */
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 140.0f, 35.0f,
                      "CAR SELECTION", vec4(0.95f, 0.95f, 0.98f, 1.0f), 2.0f);

    const ZeroCarConfig *car = zero_game_ui_get_car(gui->selected_car_idx);

    /* Spec Card Panel */
    float panel_w = 540.0f;
    float panel_h = 340.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = 90.0f;

    zero_ui_panel(&gui->ui, panel_x, panel_y, panel_w, panel_h, car->name);

    /* Tagline */
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 40.0f,
                      car->tagline, vec4(0.70f, 0.75f, 0.88f, 1.0f), 1.0f);

    /* Body Color preview swatch */
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 70.0f, "Livery Tone:", vec4(0.85f, 0.85f, 0.90f, 1.0f), 0.90f);
    Vec4 col_preview = vec4(car->body_color.x, car->body_color.y, car->body_color.z, 1.0f);
    zero_ui_draw_rect(&gui->ui, panel_x + 125.0f, panel_y + 68.0f, 40.0f, 18.0f, col_preview);
    zero_ui_draw_rect_outline(&gui->ui, panel_x + 125.0f, panel_y + 68.0f, 40.0f, 18.0f, vec4(0.8f, 0.8f, 0.8f, 1.0f), 1.0f);

    /* Numerical Specs */
    char buf[64];
    snprintf(buf, sizeof(buf), "Top Speed:    %.0f km/h", car->max_speed_kmh);
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 105.0f, buf, vec4(0.90f, 0.90f, 0.95f, 1.0f), 1.0f);

    snprintf(buf, sizeof(buf), "Engine Power: %.0f HP", car->engine_power);
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 130.0f, buf, vec4(0.90f, 0.90f, 0.95f, 1.0f), 1.0f);

    snprintf(buf, sizeof(buf), "Curb Weight:  %.0f kg", car->mass);
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 155.0f, buf, vec4(0.90f, 0.90f, 0.95f, 1.0f), 1.0f);

    /* Performance Rating Bars */
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 195.0f, "ACCELERATION", vec4(0.80f, 0.85f, 0.95f, 1.0f), 0.85f);
    zero_ui_draw_segmented_bar(&gui->ui, panel_x + 20.0f, panel_y + 215.0f, panel_w - 40.0f, 16.0f,
                               20, car->acceleration_rating,
                               vec4(0.18f, 0.65f, 0.95f, 1.0f), vec4(0.18f, 0.20f, 0.26f, 1.0f), vec4(0.95f, 0.25f, 0.20f, 1.0f));

    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 245.0f, "HANDLING / GRIP", vec4(0.80f, 0.85f, 0.95f, 1.0f), 0.85f);
    zero_ui_draw_segmented_bar(&gui->ui, panel_x + 20.0f, panel_y + 265.0f, panel_w - 40.0f, 16.0f,
                               20, car->handling_rating,
                               vec4(0.18f, 0.85f, 0.45f, 1.0f), vec4(0.18f, 0.20f, 0.26f, 1.0f), vec4(0.95f, 0.75f, 0.15f, 1.0f));

    /* Quick Car Selection Buttons (Tabs) */
    float tab_w = 120.0f;
    float tab_h = 32.0f;
    float tab_start_x = screen_w * 0.5f - (tab_w * 4.0f + 30.0f) * 0.5f;
    float tab_y = panel_y + panel_h + 18.0f;

    for (int i = 0; i < 4; ++i) {
        float tx = tab_start_x + (float)i * (tab_w + 10.0f);
        const ZeroCarConfig *c = zero_game_ui_get_car(i);
        if (zero_ui_button_toggle(&gui->ui, tx, tab_y, tab_w, tab_h, c->name, (gui->selected_car_idx == i))) {
            gui->menu_beep_triggered = true;
            gui->selected_car_idx = i;
        }
    }

    /* Navigation Buttons */
    float nav_y = tab_y + 55.0f;
    float btn_w = 150.0f;
    float btn_h = 38.0f;

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 245.0f, nav_y, btn_w, btn_h, "< PREV CAR")) {
        gui->menu_beep_triggered = true;
        gui->selected_car_idx = (gui->selected_car_idx + 3) % 4;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 75.0f, nav_y, btn_w, btn_h, "NEXT CAR >")) {
        gui->menu_beep_triggered = true;
        gui->selected_car_idx = (gui->selected_car_idx + 1) % 4;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f + 95.0f, nav_y, btn_w, btn_h, "CONFIRM")) {
        gui->menu_beep_triggered = true;
        gui->restart_requested = true;
        gui->countdown_timer = 3.0f;
        gui->prev_countdown_timer = 3.0f;
        gui->state = ZERO_STATE_COUNTDOWN;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 75.0f, nav_y + 48.0f, btn_w, btn_h, "BACK")) {
        gui->menu_beep_triggered = true;
        gui->state = (gui->prev_state == ZERO_STATE_PAUSED) ? ZERO_STATE_PAUSED : ZERO_STATE_MAIN_MENU;
    }
}

void zero_game_ui_render_track_select(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Backdrop */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.85f));

    /* Header */
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 180.0f, 22.0f,
                      "CIRCUIT & MATCH SETUP", vec4(0.95f, 0.95f, 0.98f, 1.0f), 2.0f);

    const ZeroTrackConfig *track = zero_game_ui_get_track(gui->selected_track_idx);

    /* Track Info Card */
    float panel_w = 640.0f;
    float panel_h = 405.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = 60.0f;

    zero_ui_panel(&gui->ui, panel_x, panel_y, panel_w, panel_h, track->name);

    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 36.0f,
                      track->location, vec4(0.70f, 0.75f, 0.88f, 1.0f), 0.95f);

    /* Mini Track Preview inside the panel */
    float radar_x = panel_x + panel_w - 210.0f;
    float radar_y = panel_y + 36.0f;
    float radar_size = 185.0f;
    float dummy_ai[3] = { 0.25f, 0.50f, 0.75f };
    zero_ui_draw_track_radar(&gui->ui, radar_x, radar_y, radar_size, radar_size,
                             zero_track_get_spline(gui->selected_track_idx), ZERO_TRACK_SPLINE_COUNT, 0.0f, dummy_ai);

    char len_buf[64];
    snprintf(len_buf, sizeof(len_buf), "Length: %.0f meters", track->length_meters);
    zero_ui_draw_text(&gui->ui, panel_x + 20.0f, panel_y + 60.0f, len_buf, vec4(0.85f, 0.88f, 0.95f, 1.0f), 0.90f);

    /* --- Granular Option 1: TIME OF DAY --- */
    float opt_x = panel_x + 20.0f;
    float opt_y = panel_y + 92.0f;
    zero_ui_draw_text(&gui->ui, opt_x, opt_y, "ATMOSPHERE & TIME OF DAY:", vec4(1.0f, 0.85f, 0.20f, 1.0f), 0.95f);
    opt_y += 22.0f;
    const char *tod_labels[4] = { "DAYLIGHT", "SUNSET", "MIDNIGHT", "OVERCAST" };
    float pill_w = 90.0f;
    float pill_h = 26.0f;
    for (int t = 0; t < 4; ++t) {
        if (zero_ui_button_toggle(&gui->ui, opt_x + (float)t * (pill_w + 8.0f), opt_y, pill_w, pill_h, tod_labels[t], (gui->selected_tod_idx == t))) {
            gui->menu_beep_triggered = true;
            gui->selected_tod_idx = t;
        }
    }

    /* --- Granular Option 2: RACE LAPS --- */
    opt_y += 38.0f;
    zero_ui_draw_text(&gui->ui, opt_x, opt_y, "RACE LENGTH (LAPS):", vec4(0.05f, 0.92f, 1.0f, 1.0f), 0.95f);
    opt_y += 22.0f;
    const char *lap_labels[4] = { "1 LAP", "3 LAPS", "5 LAPS", "10 LAPS" };
    for (int l = 0; l < 4; ++l) {
        if (zero_ui_button_toggle(&gui->ui, opt_x + (float)l * (pill_w + 8.0f), opt_y, pill_w, pill_h, lap_labels[l], (gui->selected_laps_idx == l))) {
            gui->menu_beep_triggered = true;
            gui->selected_laps_idx = l;
        }
    }

    /* --- Granular Option 3: AI OPPONENTS --- */
    opt_y += 38.0f;
    zero_ui_draw_text(&gui->ui, opt_x, opt_y, "OPPONENT AI RACERS:", vec4(0.20f, 0.95f, 0.45f, 1.0f), 0.95f);
    opt_y += 22.0f;
    const char *ai_labels[4] = { "0 (SOLO)", "1 AI", "2 AI", "3 AI (FULL)" };
    for (int a = 0; a < 4; ++a) {
        if (zero_ui_button_toggle(&gui->ui, opt_x + (float)a * (pill_w + 8.0f), opt_y, pill_w, pill_h, ai_labels[a], (gui->selected_ai_count == a))) {
            gui->menu_beep_triggered = true;
            gui->selected_ai_count = a;
        }
    }

    /* Quick Track Selection Buttons (Tabs) */
    float tab_w = 170.0f;
    float tab_h = 32.0f;
    float tab_start_x = screen_w * 0.5f - (tab_w * 3.0f + 20.0f) * 0.5f;
    float tab_y = panel_y + panel_h + 12.0f;

    for (int i = 0; i < 3; ++i) {
        float tx = tab_start_x + (float)i * (tab_w + 10.0f);
        const ZeroTrackConfig *t = zero_game_ui_get_track(i);
        if (zero_ui_button_toggle(&gui->ui, tx, tab_y, tab_w, tab_h, t->name, (gui->selected_track_idx == i))) {
            gui->menu_beep_triggered = true;
            gui->selected_track_idx = i;
        }
    }

    /* Navigation Buttons */
    float nav_y = tab_y + 44.0f;
    float btn_w = 150.0f;
    float btn_h = 36.0f;

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 245.0f, nav_y, btn_w, btn_h, "< PREV TRACK")) {
        gui->menu_beep_triggered = true;
        gui->selected_track_idx = (gui->selected_track_idx + 2) % 3;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 75.0f, nav_y, btn_w, btn_h, "NEXT TRACK >")) {
        gui->menu_beep_triggered = true;
        gui->selected_track_idx = (gui->selected_track_idx + 1) % 3;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f + 95.0f, nav_y, btn_w, btn_h, "CONFIRM")) {
        gui->menu_beep_triggered = true;
        gui->restart_requested = true;
        gui->countdown_timer = 3.0f;
        gui->prev_countdown_timer = 3.0f;
        gui->state = ZERO_STATE_COUNTDOWN;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 75.0f, nav_y + 42.0f, btn_w, btn_h, "BACK")) {
        gui->menu_beep_triggered = true;
        gui->state = (gui->prev_state == ZERO_STATE_PAUSED) ? ZERO_STATE_PAUSED : ZERO_STATE_MAIN_MENU;
    }
}

void zero_game_ui_render_settings(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Backdrop */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.85f));

    /* Header */
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 180.0f, 35.0f,
                      "AUDIO & SETTINGS", vec4(0.95f, 0.95f, 0.98f, 1.0f), 2.0f);

    float panel_w = 480.0f;
    float panel_h = 320.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = 90.0f;

    zero_ui_panel(&gui->ui, panel_x, panel_y, panel_w, panel_h, "AUDIO CONFIGURATION");

    float slider_w = 360.0f;
    float slider_h = 24.0f;
    float slider_x = panel_x + 60.0f;
    float cur_y = panel_y + 60.0f;

    zero_ui_slider(&gui->ui, slider_x, cur_y, slider_w, slider_h, "Master Volume",
                   &gui->audio_settings.master_volume, 0.0f, 1.0f);

    cur_y += 55.0f;
    zero_ui_slider(&gui->ui, slider_x, cur_y, slider_w, slider_h, "Engine Rev Volume",
                   &gui->audio_settings.engine_volume, 0.0f, 1.0f);

    cur_y += 55.0f;
    zero_ui_slider(&gui->ui, slider_x, cur_y, slider_w, slider_h, "SFX & Tire Slip",
                   &gui->audio_settings.sfx_volume, 0.0f, 1.0f);

    cur_y += 50.0f;
    const char *mute_label = gui->audio_settings.is_muted ? "AUDIO MUTED: [ON]" : "AUDIO MUTED: [OFF]";
    if (zero_ui_button_toggle(&gui->ui, slider_x, cur_y, 170.0f, 32.0f, mute_label, gui->audio_settings.is_muted)) {
        gui->menu_beep_triggered = true;
        gui->audio_settings.is_muted = !gui->audio_settings.is_muted;
    }

    const char *map_label = gui->show_minimap ? "MINIMAP: [ON]" : "MINIMAP: [OFF]";
    if (zero_ui_button_toggle(&gui->ui, slider_x + 190.0f, cur_y, 170.0f, 32.0f, map_label, gui->show_minimap)) {
        gui->menu_beep_triggered = true;
        gui->show_minimap = !gui->show_minimap;
    }

    /* Back button */
    float btn_w = 180.0f;
    float btn_h = 38.0f;
    if (zero_ui_button(&gui->ui, screen_w * 0.5f - btn_w * 0.5f, panel_y + panel_h + 30.0f, btn_w, btn_h, "BACK")) {
        gui->menu_beep_triggered = true;
        gui->state = gui->prev_state;
    }
}

void zero_game_ui_render_multiplayer_menu(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.85f));

    float title_y = screen_h * 0.14f;
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 240.0f, title_y,
                      "MULTIPLAYER NETWORK", vec4(0.05f, 0.92f, 1.0f, 1.0f), 3.0f);
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 190.0f, title_y + 48.0f,
                      "UDP LISTEN-SERVER  *  60 HZ INTERPOLATION", vec4(1.0f, 0.82f, 0.15f, 0.95f), 1.0f);

    float panel_w = 520.0f;
    float panel_h = 370.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = title_y + 90.0f;

    zero_ui_draw_rect(&gui->ui, panel_x, panel_y, panel_w, panel_h, vec4(0.08f, 0.10f, 0.14f, 0.90f));
    zero_ui_draw_rect_outline(&gui->ui, panel_x, panel_y, panel_w, panel_h, vec4(0.20f, 0.35f, 0.55f, 0.85f), 1.5f);

    // 1. Callsign / Username input
    zero_ui_draw_text(&gui->ui, panel_x + 30.0f, panel_y + 25.0f, "PILOT CALLSIGN / USERNAME:", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);
    float box_w = 460.0f;
    float box_h = 36.0f;
    zero_ui_draw_rect(&gui->ui, panel_x + 30.0f, panel_y + 50.0f, box_w, box_h, vec4(0.12f, 0.15f, 0.22f, 0.95f));
    zero_ui_draw_rect_outline(&gui->ui, panel_x + 30.0f, panel_y + 50.0f, box_w, box_h, vec4(0.35f, 0.65f, 0.95f, 0.90f), 1.0f);
    zero_ui_draw_text(&gui->ui, panel_x + 42.0f, panel_y + 60.0f, (gui->player_name[0] ? gui->player_name : "Driver_1"), vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.10f);

    // Preset username buttons for quick convenience
    float name_btn_w = 105.0f;
    float name_btn_h = 24.0f;
    const char *preset_names[4] = { "ApexPilot", "GhostRacer", "DriftKing", "HyperBoost" };
    for (int n = 0; n < 4; ++n) {
        if (zero_ui_button(&gui->ui, panel_x + 30.0f + n * 118.0f, panel_y + 94.0f, name_btn_w, name_btn_h, preset_names[n])) {
            gui->menu_beep_triggered = true;
            snprintf(gui->player_name, sizeof(gui->player_name), "%s", preset_names[n]);
        }
    }

    // 2. Host Room
    float act_y = panel_y + 134.0f;
    if (zero_ui_button(&gui->ui, panel_x + 30.0f, act_y, box_w, 42.0f, "HOST NEW ROOM (CREATE)")) {
        gui->menu_beep_triggered = true;
        gui->is_hosting = true;
        gui->is_multiplayer = true;
        gui->host_room_requested = true;
        gui->player_slot = 0;
        gui->is_ready = true;
        gui->state = ZERO_STATE_ROOM_LOBBY;
    }

    // 3. Join Room Code / Host IP
    float join_y = act_y + 56.0f;
    zero_ui_draw_text(&gui->ui, panel_x + 30.0f, join_y, "ENTER ROOM CODE / HOST IP:", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);

    float code_box_w = 260.0f;
    zero_ui_draw_rect(&gui->ui, panel_x + 30.0f, join_y + 24.0f, code_box_w, 38.0f, vec4(0.12f, 0.15f, 0.22f, 0.95f));
    zero_ui_draw_rect_outline(&gui->ui, panel_x + 30.0f, join_y + 24.0f, code_box_w, 38.0f, vec4(0.35f, 0.65f, 0.95f, 0.90f), 1.0f);
    char display_code[48];
    if (gui->room_code_input[0]) {
        snprintf(display_code, sizeof(display_code), "%s_", gui->room_code_input);
    } else {
        snprintf(display_code, sizeof(display_code), "_");
    }
    zero_ui_draw_text(&gui->ui, panel_x + 45.0f, join_y + 34.0f, display_code, vec4(1.0f, 0.90f, 0.25f, 1.0f), 1.15f);

    if (zero_ui_button(&gui->ui, panel_x + 305.0f, join_y + 24.0f, 185.0f, 38.0f, "JOIN ROOM")) {
        gui->menu_beep_triggered = true;
        gui->is_hosting = false;
        gui->is_multiplayer = true;
        gui->join_room_requested = true;
        gui->is_ready = false;
        gui->state = ZERO_STATE_ROOM_LOBBY;
    }

    // Quick Connect Presets for Local Linux & LAN
    float q_btn_w = 145.0f;
    float q_btn_h = 24.0f;
    if (zero_ui_button(&gui->ui, panel_x + 30.0f, join_y + 68.0f, q_btn_w, q_btn_h, "LOCAL (127.0.0.1)")) {
        gui->menu_beep_triggered = true;
        snprintf(gui->room_code_input, sizeof(gui->room_code_input), "127.0.0.1");
    }
    if (zero_ui_button(&gui->ui, panel_x + 185.0f, join_y + 68.0f, q_btn_w, q_btn_h, "DEFAULT CODE")) {
        gui->menu_beep_triggered = true;
        snprintf(gui->room_code_input, sizeof(gui->room_code_input), "APEX01");
    }
    if (zero_ui_button(&gui->ui, panel_x + 340.0f, join_y + 68.0f, q_btn_w, q_btn_h, "CLEAR")) {
        gui->menu_beep_triggered = true;
        gui->room_code_input[0] = '\0';
    }

    // 4. Back button
    float back_w = 220.0f;
    if (zero_ui_button(&gui->ui, screen_w * 0.5f - back_w * 0.5f, panel_y + panel_h + 20.0f, back_w, 38.0f, "BACK TO MAIN MENU")) {
        gui->menu_beep_triggered = true;
        gui->state = ZERO_STATE_MAIN_MENU;
    }
}

void zero_game_ui_render_room_lobby(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.88f));

    // Header banner
    float top_y = screen_h * 0.08f;
    char code_hdr[64];
    snprintf(code_hdr, sizeof(code_hdr), "ROOM LOBBY: %s", (gui->room_code_display[0] ? gui->room_code_display : "APEX01"));
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 180.0f, top_y, code_hdr, vec4(0.05f, 0.92f, 1.0f, 1.0f), 2.6f);

    char host_sub[80];
    snprintf(host_sub, sizeof(host_sub), "ROLE: %s  *  PORT: %d  *  STATUS: %s",
             gui->is_hosting ? "ROOM LEADER (HOST)" : "GUEST DRIVER",
             (int)gui->host_port,
             gui->is_ready ? "READY" : "WAITING FOR PLAYERS");
    zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 210.0f, top_y + 42.0f, host_sub, vec4(1.0f, 0.82f, 0.15f, 0.95f), 0.95f);

    // Left Column: 4-Slot Player Roster
    float col_x = screen_w * 0.5f - 420.0f;
    float col_w = 400.0f;
    float col_y = top_y + 75.0f;

    zero_ui_draw_text(&gui->ui, col_x, col_y, "GRID ROSTER (4 DRIVER SLOTS):", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);
    float slot_y = col_y + 24.0f;
    float slot_h = 56.0f;
    for (int s = 0; s < 4; ++s) {
        float sy = slot_y + s * (slot_h + 8.0f);
        bool is_me = (s == gui->player_slot);
        Vec4 bg = is_me ? vec4(0.12f, 0.22f, 0.35f, 0.90f) : vec4(0.08f, 0.10f, 0.14f, 0.85f);
        zero_ui_draw_rect(&gui->ui, col_x, sy, col_w, slot_h, bg);
        Vec4 border = is_me ? vec4(0.05f, 0.85f, 1.0f, 0.95f) : vec4(0.20f, 0.25f, 0.35f, 0.80f);
        zero_ui_draw_rect_outline(&gui->ui, col_x, sy, col_w, slot_h, border, 1.0f);

        char slot_txt[64];
        char car_sub[64];
        if (gui->lobby_slots[s].is_connected) {
            snprintf(slot_txt, sizeof(slot_txt), "[P%d] %s%s", s + 1,
                     gui->lobby_slots[s].name,
                     (s == 0) ? " (HOST)" : (is_me ? " (YOU)" : ""));
            int c_idx = gui->lobby_slots[s].car_idx;
            if (c_idx < 0 || c_idx >= 4) c_idx = s;
            snprintf(car_sub, sizeof(car_sub), "CAR: %s  *  PING: %dms  *  %s",
                     zero_game_ui_get_car(c_idx)->name,
                     (int)gui->lobby_slots[s].ping_ms,
                     gui->lobby_slots[s].is_ready ? "READY" : "STANDBY");
        } else if (is_me) {
            snprintf(slot_txt, sizeof(slot_txt), "[P%d] %s (YOU%s)", s + 1,
                     gui->player_name[0] ? gui->player_name : "Driver",
                     gui->is_hosting ? "/HOST" : "");
            snprintf(car_sub, sizeof(car_sub), "CAR: %s  *  PING: 0ms  *  %s",
                     zero_game_ui_get_car(gui->selected_car_idx)->name,
                     gui->is_ready ? "READY" : "STANDBY");
        } else {
            snprintf(slot_txt, sizeof(slot_txt), "[P%d] OPEN / AI RACER %d", s + 1, s);
            snprintf(car_sub, sizeof(car_sub), "CAR: %s  *  STATUS: STANDBY", zero_game_ui_get_car(s)->name);
        }
        zero_ui_draw_text(&gui->ui, col_x + 14.0f, sy + 10.0f, slot_txt, vec4(0.95f, 0.95f, 0.98f, 1.0f), 1.05f);
        zero_ui_draw_text(&gui->ui, col_x + 14.0f, sy + 32.0f, car_sub, vec4(0.65f, 0.75f, 0.88f, 0.90f), 0.85f);

        // Host Member Controls: Kick active guests, or toggle empty slot status (Open / AI Bot / Locked)
        if (gui->is_hosting && s != 0) {
            if (gui->lobby_slots[s].is_connected) {
                if (zero_ui_button(&gui->ui, col_x + col_w - 75.0f, sy + 14.0f, 65.0f, 28.0f, "KICK")) {
                    gui->menu_beep_triggered = true;
                    gui->kick_requested_slot = s;
                }
            } else {
                const char *st_txt = (gui->slot_type[s] == 0) ? "[OPEN]" :
                                     (gui->slot_type[s] == 1) ? "[BOT]" : "[LOCK]";
                if (zero_ui_button(&gui->ui, col_x + col_w - 85.0f, sy + 14.0f, 75.0f, 28.0f, st_txt)) {
                    gui->menu_beep_triggered = true;
                    gui->toggle_slot_requested = s;
                }
            }
        }
    }

    // Right Column: Track, Match Combo & Car Customization
    float right_x = screen_w * 0.5f + 20.0f;
    float right_w = 400.0f;
    float right_y = top_y + 75.0f;

    // Track Selector Card
    const ZeroTrackConfig *track = zero_game_ui_get_track(gui->selected_track_idx);
    zero_ui_draw_text(&gui->ui, right_x, right_y, "CIRCUIT / MAP SELECTION:", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);
    float t_card_y = right_y + 22.0f;
    zero_ui_draw_rect(&gui->ui, right_x, t_card_y, right_w, 60.0f, vec4(0.08f, 0.10f, 0.14f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, right_x, t_card_y, right_w, 60.0f, vec4(0.20f, 0.35f, 0.55f, 0.85f), 1.0f);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, t_card_y + 10.0f, track->name, vec4(0.98f, 0.85f, 0.15f, 1.0f), 1.15f);
    char trk_sub[80];
    snprintf(trk_sub, sizeof(trk_sub), "%s  *  %.0fm", track->location, track->length_meters);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, t_card_y + 34.0f, trk_sub, vec4(0.70f, 0.75f, 0.85f, 0.90f), 0.80f);

    if (gui->is_hosting) {
        if (zero_ui_button(&gui->ui, right_x + right_w - 95.0f, t_card_y + 15.0f, 85.0f, 28.0f, "NEXT MAP >")) {
            gui->menu_beep_triggered = true;
            gui->selected_track_idx = (gui->selected_track_idx + 1) % 3;
        }
    }

    // Match Rules & Atmosphere Card (Granular Combo Control)
    float r_card_y = t_card_y + 70.0f;
    zero_ui_draw_text(&gui->ui, right_x, r_card_y, "MATCH RULES & ATMOSPHERE:", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);
    r_card_y += 22.0f;
    zero_ui_draw_rect(&gui->ui, right_x, r_card_y, right_w, 110.0f, vec4(0.08f, 0.10f, 0.14f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, right_x, r_card_y, right_w, 110.0f, vec4(0.20f, 0.35f, 0.55f, 0.85f), 1.0f);

    const char *tod_names[4] = { "DAYLIGHT (14:30)", "GOLDEN SUNSET (18:00)", "MIDNIGHT NEON (23:30)", "OVERCAST FOG (08:00)" };
    const char *lap_names[4] = { "1 LAP (SPRINT)", "3 LAPS (STANDARD)", "5 LAPS (PRO)", "10 LAPS (ENDURANCE)" };
    const char *ai_names[4]  = { "0 (HUMANS ONLY)", "1 AI BOT", "2 AI BOTS", "3 AI BOTS (FULL)" };

    // Row 1: Time of Day
    char tod_str[64];
    snprintf(tod_str, sizeof(tod_str), "TIME: %s", tod_names[gui->selected_tod_idx % 4]);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, r_card_y + 10.0f, tod_str, vec4(1.0f, 0.85f, 0.20f, 1.0f), 0.90f);
    if (gui->is_hosting) {
        if (zero_ui_button(&gui->ui, right_x + right_w - 85.0f, r_card_y + 8.0f, 75.0f, 22.0f, "CHANGE >")) {
            gui->menu_beep_triggered = true;
            gui->selected_tod_idx = (gui->selected_tod_idx + 1) % 4;
        }
    }

    // Row 2: Laps
    char lap_str[64];
    snprintf(lap_str, sizeof(lap_str), "LAPS: %s", lap_names[gui->selected_laps_idx % 4]);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, r_card_y + 44.0f, lap_str, vec4(0.05f, 0.92f, 1.0f, 1.0f), 0.90f);
    if (gui->is_hosting) {
        if (zero_ui_button(&gui->ui, right_x + right_w - 85.0f, r_card_y + 42.0f, 75.0f, 22.0f, "CHANGE >")) {
            gui->menu_beep_triggered = true;
            gui->selected_laps_idx = (gui->selected_laps_idx + 1) % 4;
        }
    }

    // Row 3: AI Opponents
    char ai_str[64];
    snprintf(ai_str, sizeof(ai_str), "AI FILL: %s", ai_names[gui->selected_ai_count % 4]);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, r_card_y + 78.0f, ai_str, vec4(0.20f, 0.95f, 0.45f, 1.0f), 0.90f);
    if (gui->is_hosting) {
        if (zero_ui_button(&gui->ui, right_x + right_w - 85.0f, r_card_y + 76.0f, 75.0f, 22.0f, "CHANGE >")) {
            gui->menu_beep_triggered = true;
            gui->selected_ai_count = (gui->selected_ai_count + 1) % 4;
        }
    }

    // Car Selector Card
    const ZeroCarConfig *car = zero_game_ui_get_car(gui->selected_car_idx);
    float c_card_y = r_card_y + 120.0f;
    zero_ui_draw_text(&gui->ui, right_x, c_card_y, "YOUR RACING MACHINE:", vec4(0.85f, 0.88f, 0.92f, 1.0f), 1.0f);
    c_card_y += 22.0f;
    zero_ui_draw_rect(&gui->ui, right_x, c_card_y, right_w, 85.0f, vec4(0.08f, 0.10f, 0.14f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, right_x, c_card_y, right_w, 85.0f, vec4(0.20f, 0.35f, 0.55f, 0.85f), 1.0f);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, c_card_y + 10.0f, car->name, vec4(0.05f, 0.92f, 1.0f, 1.0f), 1.15f);
    char car_sub[80];
    snprintf(car_sub, sizeof(car_sub), "TOP SPEED: %.0f KM/H  *  %s", car->max_speed_kmh, car->tagline);
    zero_ui_draw_text(&gui->ui, right_x + 14.0f, c_card_y + 32.0f, car_sub, vec4(0.70f, 0.75f, 0.85f, 0.90f), 0.80f);

    if (zero_ui_button(&gui->ui, right_x + 14.0f, c_card_y + 52.0f, 110.0f, 24.0f, "< PREV CAR")) {
        gui->menu_beep_triggered = true;
        gui->selected_car_idx = (gui->selected_car_idx + 3) % 4;
    }
    if (zero_ui_button(&gui->ui, right_x + 135.0f, c_card_y + 52.0f, 110.0f, 24.0f, "NEXT CAR >")) {
        gui->menu_beep_triggered = true;
        gui->selected_car_idx = (gui->selected_car_idx + 1) % 4;
    }

    // Action Row (Ready & Start)
    float btm_y = screen_h - 75.0f;
    float act_btn_w = 190.0f;
    float act_btn_h = 42.0f;

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 310.0f, btm_y, act_btn_w, act_btn_h, "LEAVE ROOM")) {
        gui->menu_beep_triggered = true;
        gui->leave_room_requested = true;
        gui->state = ZERO_STATE_MULTIPLAYER_MENU;
    }

    const char *ready_txt = gui->is_ready ? "READY (CONFIRMED) [v]" : "TOGGLE READY [ ]";
    if (zero_ui_button(&gui->ui, screen_w * 0.5f - 95.0f, btm_y, act_btn_w, act_btn_h, ready_txt)) {
        gui->menu_beep_triggered = true;
        gui->is_ready = !gui->is_ready;
    }

    if (gui->is_hosting) {
        if (zero_ui_button(&gui->ui, screen_w * 0.5f + 120.0f, btm_y, act_btn_w, act_btn_h, "START RACE >>")) {
            gui->menu_beep_triggered = true;
            gui->start_race_requested = true;
            gui->restart_requested = true;
            gui->countdown_timer = 3.0f;
            gui->prev_countdown_timer = 3.0f;
            gui->state = ZERO_STATE_COUNTDOWN;
        }
    }

    // Modal Alert: If guest was kicked by host
    if (gui->was_kicked) {
        float pop_w = 480.0f;
        float pop_h = 160.0f;
        float pop_x = screen_w * 0.5f - pop_w * 0.5f;
        float pop_y = screen_h * 0.38f;
        zero_ui_draw_rect(&gui->ui, pop_x, pop_y, pop_w, pop_h, vec4(0.12f, 0.04f, 0.05f, 0.96f));
        zero_ui_draw_rect_outline(&gui->ui, pop_x, pop_y, pop_w, pop_h, vec4(0.95f, 0.20f, 0.15f, 1.0f), 2.0f);
        zero_ui_draw_text(&gui->ui, pop_x + 30.0f, pop_y + 25.0f, "REMOVED FROM ROOM", vec4(1.0f, 0.3f, 0.25f, 1.0f), 1.5f);
        char r_buf[80];
        snprintf(r_buf, sizeof(r_buf), "Notice: %s", gui->kick_reason[0] ? gui->kick_reason : "Host removed you from the session.");
        zero_ui_draw_text(&gui->ui, pop_x + 30.0f, pop_y + 65.0f, r_buf, vec4(0.90f, 0.90f, 0.95f, 1.0f), 0.95f);
        if (zero_ui_button(&gui->ui, pop_x + pop_w * 0.5f - 60.0f, pop_y + 110.0f, 120.0f, 32.0f, "DISMISS")) {
            gui->was_kicked = false;
        }
    }
}

void zero_game_ui_render_countdown(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Centered prominent countdown banner */
    float banner_w = 320.0f;
    float banner_h = 130.0f;
    float banner_x = screen_w * 0.5f - banner_w * 0.5f;
    float banner_y = screen_h * 0.35f;

    zero_ui_draw_rect(&gui->ui, banner_x, banner_y, banner_w, banner_h, vec4(0.06f, 0.08f, 0.12f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, banner_x, banner_y, banner_w, banner_h, vec4(0.35f, 0.40f, 0.55f, 0.95f), 2.0f);

    zero_ui_draw_text(&gui->ui, banner_x + 85.0f, banner_y + 16.0f, "STARTING GRID", vec4(0.70f, 0.75f, 0.85f, 0.9f), 0.90f);

    float text_y = banner_y + 44.0f;
    if (gui->countdown_timer > 2.0f) {
        zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 22.0f, text_y, "3", vec4(1.0f, 0.25f, 0.20f, 1.0f), 5.0f);
    } else if (gui->countdown_timer > 1.0f) {
        zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 22.0f, text_y, "2", vec4(1.0f, 0.65f, 0.15f, 1.0f), 5.0f);
    } else if (gui->countdown_timer > 0.0f) {
        zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 22.0f, text_y, "1", vec4(1.0f, 0.95f, 0.20f, 1.0f), 5.0f);
    } else {
        zero_ui_draw_text(&gui->ui, screen_w * 0.5f - 60.0f, text_y, "GO!", vec4(0.15f, 0.98f, 0.35f, 1.0f), 5.0f);
    }
}

void zero_game_ui_render_hud(ZeroGameUI *gui, const ZeroGameTelemetry *telem, float screen_w, float screen_h) {
    if (!gui) return;

    /* Fallback default telemetry if NULL */
    ZeroGameTelemetry default_telem;
    if (!telem) {
        memset(&default_telem, 0, sizeof(default_telem));
        default_telem.speed_kmh = 0.0f;
        default_telem.engine_rpm = 950.0f;
        default_telem.gear = 1;
        default_telem.is_automatic = true;
        default_telem.current_lap = 1;
        default_telem.total_laps = 3;
        default_telem.race_position = 1;
        default_telem.total_cars = 4;
        telem = &default_telem;
    }

    /* 1. Tachometer & Analog/Digital RPM (Bottom-Right) */
    float tach_cx = screen_w - 150.0f;
    float tach_cy = screen_h - 130.0f;
    float tach_radius = 80.0f;
    float start_angle = 0.75f * (float)M_PI; /* 135 deg */
    float end_angle = 2.25f * (float)M_PI;   /* 405 deg */
    float rpm_val = telem->engine_rpm;
    if (rpm_val < 0.0f) rpm_val = 0.0f;
    float rpm_pct = rpm_val / 9000.0f;
    if (rpm_pct > 1.0f) rpm_pct = 1.0f;

    Vec4 active_rpm_col = (rpm_val >= 8200.0f) ? vec4(1.0f, 0.20f, 0.15f, 1.0f) : vec4(0.15f, 0.85f, 0.95f, 1.0f);
    Vec4 bg_arc_col = vec4(0.12f, 0.14f, 0.18f, 0.75f);
    zero_ui_draw_arc_gauge(&gui->ui, tach_cx, tach_cy, tach_radius, start_angle, end_angle,
                           rpm_pct, active_rpm_col, bg_arc_col, 12.0f);

    /* Four-Point Diamond Star Glint at Needle Tip (Frames 1-4) */
    float needle_ang = start_angle + rpm_pct * (end_angle - start_angle);
    float glint_x = tach_cx + cosf(needle_ang) * (tach_radius - 8.0f);
    float glint_y = tach_cy + sinf(needle_ang) * (tach_radius - 8.0f);
    zero_ui_draw_rect(&gui->ui, glint_x - 8.0f, glint_y - 1.5f, 16.0f, 3.0f, vec4(1.0f, 1.0f, 0.95f, 0.95f));
    zero_ui_draw_rect(&gui->ui, glint_x - 1.5f, glint_y - 8.0f, 3.0f, 16.0f, vec4(1.0f, 1.0f, 0.95f, 0.95f));

    /* Segmented Rev Bar under Tachometer */
    zero_ui_draw_segmented_bar(&gui->ui, tach_cx - 65.0f, tach_cy + 42.0f, 130.0f, 8.0f,
                                16, rpm_pct,
                                vec4(0.15f, 0.85f, 0.95f, 1.0f), vec4(0.12f, 0.14f, 0.18f, 0.9f), vec4(1.0f, 0.20f, 0.15f, 1.0f));

    /* RPM & Speed Readout centered on gauge (Frames 1-4) */
    zero_ui_draw_text(&gui->ui, tach_cx - 24.0f, tach_cy - 12.0f, "RPPM", vec4(0.70f, 0.78f, 0.88f, 0.85f), 0.75f);

    float speed_mph = telem->speed_kmh * 0.621371f;
    char speed_buf[32];
    snprintf(speed_buf, sizeof(speed_buf), "%.0f MPH", speed_mph);
    zero_ui_draw_text(&gui->ui, tach_cx - 40.0f, tach_cy + 8.0f, speed_buf, vec4(0.98f, 0.98f, 1.0f, 1.0f), 1.55f);

    /* Gear indicator badge */
    char gear_str[8];
    if (telem->gear == -1) {
        snprintf(gear_str, sizeof(gear_str), "R");
    } else if (telem->gear == 0) {
        snprintf(gear_str, sizeof(gear_str), "N");
    } else {
        snprintf(gear_str, sizeof(gear_str), "%d", telem->gear);
    }
    Vec4 gear_col = (telem->gear == -1) ? vec4(1.0f, 0.3f, 0.2f, 1.0f) :
                    (telem->gear == 0) ? vec4(1.0f, 0.85f, 0.2f, 1.0f) : vec4(0.2f, 0.95f, 0.4f, 1.0f);

    zero_ui_draw_rect(&gui->ui, tach_cx - 88.0f, tach_cy - 12.0f, 26.0f, 26.0f, vec4(0.08f, 0.10f, 0.14f, 0.85f));
    zero_ui_draw_rect_outline(&gui->ui, tach_cx - 88.0f, tach_cy - 12.0f, 26.0f, 26.0f, gear_col, 1.0f);
    zero_ui_draw_text(&gui->ui, tach_cx - 81.0f, tach_cy - 7.0f, gear_str, gear_col, 1.4f);

    if (telem->is_automatic) {
        zero_ui_draw_text(&gui->ui, tach_cx - 96.0f, tach_cy + 18.0f, "AUTO", vec4(0.65f, 0.70f, 0.80f, 0.85f), 0.70f);
    }

    /* 3. Lap & Position Card (Top-Left) - Sleek Frosted Glass with Neon Cyan Accent & 32px Margin */
    float pos_card_w = 210.0f;
    float pos_card_h = 78.0f;
    float pos_card_x = 32.0f;
    float pos_card_y = 28.0f;

    // Frosted dark slate carbon glass panel
    zero_ui_draw_rect(&gui->ui, pos_card_x, pos_card_y, pos_card_w, pos_card_h, vec4(0.04f, 0.05f, 0.08f, 0.90f));
    zero_ui_draw_rect_outline(&gui->ui, pos_card_x, pos_card_y, pos_card_w, pos_card_h, vec4(0.05f, 0.85f, 0.95f, 0.60f), 1.5f);
    // Cyan top accent strip
    zero_ui_draw_rect(&gui->ui, pos_card_x, pos_card_y, pos_card_w, 3.0f, vec4(0.05f, 0.92f, 1.0f, 1.0f));

    const char *pos_suffix = (telem->race_position == 1) ? "1ST" :
                             (telem->race_position == 2) ? "2ND" :
                             (telem->race_position == 3) ? "3RD" : "4TH";
    Vec4 pos_col = (telem->race_position == 1) ? vec4(1.0f, 0.85f, 0.15f, 1.0f) :
                   (telem->race_position == 2) ? vec4(0.85f, 0.90f, 0.98f, 1.0f) :
                   (telem->race_position == 3) ? vec4(0.92f, 0.58f, 0.22f, 1.0f) : vec4(0.70f, 0.75f, 0.85f, 1.0f);

    char pos_buf[32];
    snprintf(pos_buf, sizeof(pos_buf), "POS  %s", pos_suffix);
    zero_ui_draw_text(&gui->ui, pos_card_x + 14.0f, pos_card_y + 12.0f, pos_buf, pos_col, 1.5f);

    char lap_buf[32];
    snprintf(lap_buf, sizeof(lap_buf), "LAP  %d / %d", telem->current_lap, telem->total_laps > 0 ? telem->total_laps : 3);
    zero_ui_draw_text(&gui->ui, pos_card_x + 14.0f, pos_card_y + 45.0f, lap_buf, vec4(0.85f, 0.90f, 0.98f, 0.95f), 1.15f);

    /* AI Driver Teaching Status Badge */
    float badge_w = 210.0f;
    float badge_h = 28.0f;
    float badge_x = pos_card_x;
    float badge_y = pos_card_y + pos_card_h + 8.0f;
    if (telem->ai_teach_laps == 0) {
        zero_ui_draw_rect(&gui->ui, badge_x, badge_y, badge_w, badge_h, vec4(0.02f, 0.10f, 0.16f, 0.90f));
        zero_ui_draw_rect_outline(&gui->ui, badge_x, badge_y, badge_w, badge_h, vec4(0.05f, 0.85f, 0.95f, 0.70f), 1.2f);
        zero_ui_draw_rect(&gui->ui, badge_x, badge_y, 4.0f, badge_h, vec4(0.05f, 0.95f, 1.0f, 1.0f));
        zero_ui_draw_text(&gui->ui, badge_x + 10.0f, badge_y + 7.0f, "AI TEACH: RECORDING LAP 1", vec4(0.15f, 0.95f, 1.0f, 1.0f), 0.90f);
    } else {
        zero_ui_draw_rect(&gui->ui, badge_x, badge_y, badge_w, badge_h, vec4(0.14f, 0.10f, 0.02f, 0.90f));
        zero_ui_draw_rect_outline(&gui->ui, badge_x, badge_y, badge_w, badge_h, vec4(1.0f, 0.85f, 0.15f, 0.70f), 1.2f);
        zero_ui_draw_rect(&gui->ui, badge_x, badge_y, 4.0f, badge_h, vec4(1.0f, 0.85f, 0.15f, 1.0f));
        char teach_buf[48];
        snprintf(teach_buf, sizeof(teach_buf), "AI TAUGHT BY DRIVER (%d LAPS)", telem->ai_teach_laps);
        zero_ui_draw_text(&gui->ui, badge_x + 10.0f, badge_y + 7.0f, teach_buf, vec4(1.0f, 0.90f, 0.25f, 1.0f), 0.85f);
    }

    /* 4. Lap Times & Split Delta Card (Top-Center) */
    float time_card_w = 320.0f;
    float time_card_h = 96.0f;
    float time_card_x = screen_w * 0.5f - time_card_w * 0.5f;
    float time_card_y = 20.0f;

    zero_ui_draw_rect(&gui->ui, time_card_x, time_card_y, time_card_w, time_card_h, vec4(0.04f, 0.05f, 0.08f, 0.90f));
    zero_ui_draw_rect_outline(&gui->ui, time_card_x, time_card_y, time_card_w, time_card_h, vec4(0.20f, 0.25f, 0.35f, 0.85f), 1.5f);
    // Gold top accent strip
    zero_ui_draw_rect(&gui->ui, time_card_x, time_card_y, time_card_w, 3.0f, vec4(1.0f, 0.80f, 0.15f, 0.95f));

    char cur_time_str[32];
    format_lap_time(telem->current_lap_time, cur_time_str, sizeof(cur_time_str));
    zero_ui_draw_text(&gui->ui, time_card_x + 16.0f, time_card_y + 12.0f, "TIME", vec4(0.05f, 0.90f, 1.0f, 0.95f), 1.20f);
    zero_ui_draw_text(&gui->ui, time_card_x + 85.0f, time_card_y + 12.0f, cur_time_str, vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.20f);

    char best_time_str[32];
    format_lap_time(telem->best_lap_time, best_time_str, sizeof(best_time_str));
    zero_ui_draw_text(&gui->ui, time_card_x + 16.0f, time_card_y + 40.0f, "BEST", vec4(0.05f, 0.90f, 1.0f, 0.95f), 1.05f);
    zero_ui_draw_text(&gui->ui, time_card_x + 85.0f, time_card_y + 40.0f, best_time_str, vec4(0.05f, 0.90f, 1.0f, 0.95f), 1.05f);

    char split_buf[32];
    Vec4 split_col = vec4(0.85f, 0.88f, 0.92f, 1.0f);
    if (telem->split_delta < -0.001f) {
        snprintf(split_buf, sizeof(split_buf), "SPLIT: %.2fs", telem->split_delta);
        split_col = vec4(0.20f, 0.95f, 0.40f, 1.0f); /* Green = ahead */
    } else if (telem->split_delta > 0.001f) {
        snprintf(split_buf, sizeof(split_buf), "SPLIT: +%.2fs", telem->split_delta);
        split_col = vec4(1.0f, 0.30f, 0.25f, 1.0f); /* Red = behind */
    } else {
        snprintf(split_buf, sizeof(split_buf), "SPLIT:  0.00s");
    }
    zero_ui_draw_text(&gui->ui, time_card_x + 16.0f, time_card_y + 66.0f, split_buf, split_col, 0.95f);

    /* 5. Arcade Adrenaline: Multi-Tier Nitro & Shockwave Readiness HUD */
    float nitro_bar_w = 160.0f;
    float nitro_bar_h = 12.0f;
    float nitro_bar_x = tach_cx - 80.0f;
    float nitro_bar_y = tach_cy + 56.0f;

    // Nitro background slot with beveled border
    zero_ui_draw_rect(&gui->ui, nitro_bar_x, nitro_bar_y, nitro_bar_w, nitro_bar_h, vec4(0.04f, 0.06f, 0.09f, 0.94f));
    zero_ui_draw_rect_outline(&gui->ui, nitro_bar_x, nitro_bar_y, nitro_bar_w, nitro_bar_h, vec4(0.20f, 0.35f, 0.55f, 0.95f), 1.2f);

    float nitro_pct = fminf(1.0f, fmaxf(0.0f, telem->nitro_meter));
    Vec4 nitro_col = telem->is_shockwave ? vec4(0.95f, 0.20f, 1.80f, 1.0f) :
                     telem->is_boosting  ? vec4(1.0f, 0.15f, 0.65f, 1.0f) :
                     (nitro_pct >= 0.75f) ? vec4(0.20f, 0.95f, 1.0f, 1.0f) : vec4(0.05f, 0.70f, 0.92f, 0.90f);

    if (nitro_pct > 0.01f) {
        zero_ui_draw_rect(&gui->ui, nitro_bar_x + 1.0f, nitro_bar_y + 1.0f, (nitro_bar_w - 2.0f) * nitro_pct, nitro_bar_h - 2.0f, nitro_col);
    }
    // Tier 2 Shockwave Threshold Marker (at 75%)
    float tier2_x = nitro_bar_x + (nitro_bar_w - 2.0f) * 0.75f;
    zero_ui_draw_rect(&gui->ui, tier2_x, nitro_bar_y, 2.0f, nitro_bar_h, vec4(1.0f, 1.0f, 1.0f, 0.85f));

    const char *nitro_label = telem->is_shockwave ? "⚡ SHOCKWAVE ACTIVE! ⚡" :
                              telem->is_boosting  ? ">> OVERDRIVE! <<" :
                              (nitro_pct >= 0.75f ? "⚡ SHOCKWAVE READY ⚡" : "NITRO BOOST");
    zero_ui_draw_text(&gui->ui, nitro_bar_x + 12.0f, nitro_bar_y + 15.0f, nitro_label, nitro_col, 0.80f);

    // Slipstream Drafting Notification
    if (telem->draft_factor > 0.15f) {
        float draft_w = 260.0f;
        float draft_h = 32.0f;
        float draft_x = screen_w * 0.5f - draft_w * 0.5f;
        float draft_y = 150.0f;
        zero_ui_draw_rect(&gui->ui, draft_x, draft_y, draft_w, draft_h, vec4(0.02f, 0.55f, 0.95f, 0.85f));
        zero_ui_draw_rect_outline(&gui->ui, draft_x, draft_y, draft_w, draft_h, vec4(0.40f, 0.95f, 1.0f, 1.0f), 1.5f);
        zero_ui_draw_text(&gui->ui, draft_x + 14.0f, draft_y + 7.0f, ">> SLIPSTREAM DRAFTING <<", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.05f);
    }

    /* 6. Drift Banner & Score (Center screen when drifting with dynamic tier badges - Frame 2) */
    if (telem->is_drifting) {
        float drift_w = 420.0f;
        float drift_h = 42.0f;
        float drift_x = screen_w * 0.5f - drift_w * 0.5f;
        float drift_y = 138.0f;
        float angle_abs = fabsf(telem->drift_angle);

        const char *tier_label = (angle_abs > 35.0f || telem->drift_score > 800.0f) ? "HYPER DRIFT" :
                                 (angle_abs > 20.0f || telem->drift_score > 350.0f) ? "SUPER DRIFT" : "DRIFT";

        zero_ui_draw_rect(&gui->ui, drift_x, drift_y, drift_w, drift_h, vec4(0.04f, 0.05f, 0.08f, 0.75f));
        zero_ui_draw_rect_outline(&gui->ui, drift_x, drift_y, drift_w, drift_h, vec4(0.35f, 0.45f, 0.55f, 0.45f), 1.0f);

        char drift_label_buf[48];
        snprintf(drift_label_buf, sizeof(drift_label_buf), "%s %.0f DEG", tier_label, angle_abs);
        zero_ui_draw_text(&gui->ui, drift_x + 18.0f, drift_y + 11.0f, drift_label_buf, vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.15f);

        char pts_buf[32];
        snprintf(pts_buf, sizeof(pts_buf), "+%.0f PTS", telem->drift_score);
        zero_ui_draw_text(&gui->ui, drift_x + 280.0f, drift_y + 11.0f, pts_buf, vec4(0.18f, 0.98f, 0.40f, 1.0f), 1.15f);
    }

    /* 6b. Kinetic Events: Shockwave, 360 Stunt, Takedown and Near-Miss Popups */
    if (telem->is_shockwave) {
        float sw_w = 340.0f;
        float sw_h = 44.0f;
        float sw_x = screen_w * 0.5f - sw_w * 0.5f;
        float sw_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, sw_x, sw_y, sw_w, sw_h, vec4(0.52f, 0.06f, 0.88f, 0.94f));
        zero_ui_draw_rect_outline(&gui->ui, sw_x, sw_y, sw_w, sw_h, vec4(0.30f, 0.96f, 1.0f, 1.0f), 2.5f);
        zero_ui_draw_text(&gui->ui, sw_x + 20.0f, sw_y + 11.0f, "NITRO SHOCKWAVE ACTIVE!", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.25f);
    } else if (telem->barrel_roll_timer > 0.05f) {
        float br_w = 330.0f;
        float br_h = 44.0f;
        float br_x = screen_w * 0.5f - br_w * 0.5f;
        float br_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, br_x, br_y, br_w, br_h, vec4(0.08f, 0.48f, 0.95f, 0.94f));
        zero_ui_draw_rect_outline(&gui->ui, br_x, br_y, br_w, br_h, vec4(1.0f, 0.25f, 0.85f, 1.0f), 2.5f);
        zero_ui_draw_text(&gui->ui, br_x + 18.0f, br_y + 11.0f, "BARREL ROLL! +1200 PTS", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.20f);
    } else if (telem->stunt_timer > 0.05f) {
        float st_w = 330.0f;
        float st_h = 44.0f;
        float st_x = screen_w * 0.5f - st_w * 0.5f;
        float st_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, st_x, st_y, st_w, st_h, vec4(0.95f, 0.42f, 0.05f, 0.94f));
        zero_ui_draw_rect_outline(&gui->ui, st_x, st_y, st_w, st_h, vec4(1.0f, 0.95f, 0.20f, 1.0f), 2.5f);
        zero_ui_draw_text(&gui->ui, st_x + 16.0f, st_y + 11.0f, "360 FLAT SPIN! +1000 PTS", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.20f);
    } else if (telem->takedown_timer > 0.05f) {
        float tk_w = 320.0f;
        float tk_h = 44.0f;
        float tk_x = screen_w * 0.5f - tk_w * 0.5f;
        float tk_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, tk_x, tk_y, tk_w, tk_h, vec4(0.85f, 0.08f, 0.12f, 0.92f));
        zero_ui_draw_rect_outline(&gui->ui, tk_x, tk_y, tk_w, tk_h, vec4(1.0f, 0.85f, 0.20f, 1.0f), 2.0f);
        zero_ui_draw_text(&gui->ui, tk_x + 18.0f, tk_y + 11.0f, "TAKEDOWN! +500 PTS", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.25f);
    } else if (telem->near_miss_timer > 0.05f) {
        float nm_w = 290.0f;
        float nm_h = 38.0f;
        float nm_x = screen_w * 0.5f - nm_w * 0.5f;
        float nm_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, nm_x, nm_y, nm_w, nm_h, vec4(0.04f, 0.65f, 0.85f, 0.90f));
        zero_ui_draw_rect_outline(&gui->ui, nm_x, nm_y, nm_w, nm_h, vec4(0.35f, 0.95f, 1.0f, 1.0f), 1.5f);
        zero_ui_draw_text(&gui->ui, nm_x + 16.0f, nm_y + 9.0f, "NEAR MISS! +250 PTS", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.15f);
    } else if (telem->jump_landing_timer > 0.05f) {
        float jl_w = 420.0f;
        float jl_h = 42.0f;
        float jl_x = screen_w * 0.5f - jl_w * 0.5f;
        float jl_y = 138.0f;
        zero_ui_draw_rect(&gui->ui, jl_x, jl_y, jl_w, jl_h, vec4(0.04f, 0.05f, 0.08f, 0.75f));
        zero_ui_draw_rect_outline(&gui->ui, jl_x, jl_y, jl_w, jl_h, vec4(0.35f, 0.45f, 0.55f, 0.45f), 1.0f);
        zero_ui_draw_text(&gui->ui, jl_x + 22.0f, jl_y + 11.0f, "PERFECT LANDING!", vec4(1.0f, 1.0f, 1.0f, 1.0f), 1.20f);
        zero_ui_draw_text(&gui->ui, jl_x + 280.0f, jl_y + 11.0f, "+690 PTS", vec4(0.18f, 0.98f, 0.40f, 1.0f), 1.20f);
    } else if (telem->airtime > 0.35f) {
        float at_w = 300.0f;
        float at_h = 38.0f;
        float at_x = screen_w * 0.5f - at_w * 0.5f;
        float at_y = 195.0f;
        zero_ui_draw_rect(&gui->ui, at_x, at_y, at_w, at_h, vec4(0.12f, 0.15f, 0.28f, 0.90f));
        zero_ui_draw_rect_outline(&gui->ui, at_x, at_y, at_w, at_h, vec4(0.25f, 0.95f, 1.0f, 1.0f), 1.8f);
        char air_buf[48];
        snprintf(air_buf, sizeof(air_buf), "AIRTIME: %.2fs", telem->airtime);
        zero_ui_draw_text(&gui->ui, at_x + 36.0f, at_y + 9.0f, air_buf, vec4(0.35f, 0.95f, 1.0f, 1.0f), 1.15f);
    }

    /* 7. Minimap / Track Radar (Bottom-Left with 32px safe-area margin) */
    if (gui->show_minimap) {
        float radar_w = 180.0f;
        float radar_h = 180.0f;
        float radar_x = 32.0f;
        float radar_y = screen_h - radar_h - 32.0f;
        zero_ui_draw_track_radar(&gui->ui, radar_x, radar_y, radar_w, radar_h,
                                 zero_track_get_spline(gui->selected_track_idx), ZERO_TRACK_SPLINE_COUNT,
                                 telem->player_spline_t, telem->ai_spline_t);
    }

    /* 8. Controls Hint Guide & Active Camera Badge (Top-Right with Dark Glass Backing Plate) */
    float ctrl_card_w = 460.0f;
    float ctrl_card_h = 42.0f;
    float ctrl_card_x = screen_w - ctrl_card_w - 32.0f;
    float ctrl_card_y = 20.0f;
    zero_ui_draw_rect(&gui->ui, ctrl_card_x, ctrl_card_y, ctrl_card_w, ctrl_card_h, vec4(0.04f, 0.05f, 0.08f, 0.78f));
    zero_ui_draw_rect_outline(&gui->ui, ctrl_card_x, ctrl_card_y, ctrl_card_w, ctrl_card_h, vec4(0.15f, 0.22f, 0.32f, 0.65f), 1.0f);
    zero_ui_draw_text(&gui->ui, ctrl_card_x + 12.0f, ctrl_card_y + 8.0f,
                      "[SPACE] BOOST [C] CAM 1 | TRACK [R] RESET", vec4(0.70f, 0.78f, 0.88f, 0.90f), 0.80f);

    const char *cam_mode_names[5] = {
        "CHASE CAM",
        "HOOD CAM",
        "COCKPIT CAM",
        "BUMPER CAM",
        "BROADCAST CAM"
    };
    int c_mode = gui->active_camera_mode;
    if (c_mode < 0 || c_mode >= 5) c_mode = 0;
    char cam_badge[48];
    snprintf(cam_badge, sizeof(cam_badge), "VIEW: [%s]", cam_mode_names[c_mode]);
    Vec4 cam_badge_col = (c_mode == 0) ? vec4(0.20f, 0.95f, 1.0f, 0.95f) :
                         (c_mode == 1 || c_mode == 3) ? vec4(1.0f, 0.80f, 0.15f, 0.95f) :
                         vec4(0.95f, 0.35f, 0.85f, 0.95f);
    zero_ui_draw_text(&gui->ui, ctrl_card_x + 280.0f, ctrl_card_y + 24.0f, cam_badge, cam_badge_col, 0.80f);
}

void zero_game_ui_render_pause(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Dark translucent overlay covering the full screen */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.02f, 0.03f, 0.05f, 0.78f));

    /* Pause Panel */
    float panel_w = 360.0f;
    float panel_h = 360.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = screen_h * 0.5f - panel_h * 0.5f;

    zero_ui_panel(&gui->ui, panel_x, panel_y, panel_w, panel_h, "RACE PAUSED");

    float btn_w = 260.0f;
    float btn_h = 40.0f;
    float btn_x = screen_w * 0.5f - btn_w * 0.5f;
    float start_y = panel_y + 55.0f;
    float spacing = 52.0f;

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 0.0f, btn_w, btn_h, "RESUME")) {
        gui->menu_beep_triggered = true;
        gui->state = ZERO_STATE_RACING;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 1.0f, btn_w, btn_h, "RESTART")) {
        gui->menu_beep_triggered = true;
        gui->restart_requested = true;
        gui->countdown_timer = 3.0f;
        gui->prev_countdown_timer = 3.0f;
        gui->state = ZERO_STATE_COUNTDOWN;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 2.0f, btn_w, btn_h, "CHANGE TRACK")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_PAUSED;
        gui->state = ZERO_STATE_TRACK_SELECT;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 3.0f, btn_w, btn_h, "SETTINGS")) {
        gui->menu_beep_triggered = true;
        gui->prev_state = ZERO_STATE_PAUSED;
        gui->state = ZERO_STATE_SETTINGS;
    }

    if (zero_ui_button(&gui->ui, btn_x, start_y + spacing * 4.0f, btn_w, btn_h, "QUIT TO MAIN MENU")) {
        gui->menu_beep_triggered = true;
        gui->state = ZERO_STATE_MAIN_MENU;
    }
}

void zero_game_ui_render_leaderboard(ZeroGameUI *gui, float screen_w, float screen_h) {
    if (!gui) return;

    /* Dark backdrop */
    zero_ui_draw_rect(&gui->ui, 0, 0, screen_w, screen_h, vec4(0.04f, 0.05f, 0.08f, 0.88f));

    /* Panel */
    float panel_w = 640.0f;
    float panel_h = 380.0f;
    float panel_x = screen_w * 0.5f - panel_w * 0.5f;
    float panel_y = screen_h * 0.5f - panel_h * 0.5f - 20.0f;

    zero_ui_panel(&gui->ui, panel_x, panel_y, panel_w, panel_h, "RACE FINISHED - FINAL STANDINGS");

    /* Table Column Headers */
    float cur_y = panel_y + 45.0f;
    zero_ui_draw_rect(&gui->ui, panel_x + 15.0f, cur_y, panel_w - 30.0f, 24.0f, vec4(0.16f, 0.18f, 0.24f, 1.0f));
    zero_ui_draw_text(&gui->ui, panel_x + 25.0f, cur_y + 4.0f, "POS", vec4(0.70f, 0.75f, 0.85f, 1.0f), 0.85f);
    zero_ui_draw_text(&gui->ui, panel_x + 85.0f, cur_y + 4.0f, "DRIVER", vec4(0.70f, 0.75f, 0.85f, 1.0f), 0.85f);
    zero_ui_draw_text(&gui->ui, panel_x + 225.0f, cur_y + 4.0f, "VEHICLE", vec4(0.70f, 0.75f, 0.85f, 1.0f), 0.85f);
    zero_ui_draw_text(&gui->ui, panel_x + 375.0f, cur_y + 4.0f, "TOTAL TIME", vec4(0.70f, 0.75f, 0.85f, 1.0f), 0.85f);
    zero_ui_draw_text(&gui->ui, panel_x + 505.0f, cur_y + 4.0f, "BEST LAP", vec4(0.70f, 0.75f, 0.85f, 1.0f), 0.85f);

    /* Rows */
    cur_y += 30.0f;
    for (int i = 0; i < 4; ++i) {
        Vec4 row_bg = (i % 2 == 0) ? vec4(0.10f, 0.12f, 0.16f, 0.85f) : vec4(0.13f, 0.15f, 0.20f, 0.85f);
        zero_ui_draw_rect(&gui->ui, panel_x + 15.0f, cur_y, panel_w - 30.0f, 40.0f, row_bg);

        Vec4 rank_col = (gui->podium[i].finish_position == 1) ? vec4(1.0f, 0.84f, 0.10f, 1.0f) :
                        (gui->podium[i].finish_position == 2) ? vec4(0.80f, 0.85f, 0.92f, 1.0f) :
                        (gui->podium[i].finish_position == 3) ? vec4(0.85f, 0.55f, 0.25f, 1.0f) :
                                                                vec4(0.65f, 0.70f, 0.80f, 1.0f);

        char pos_str[16];
        snprintf(pos_str, sizeof(pos_str), "%d", gui->podium[i].finish_position);
        zero_ui_draw_text(&gui->ui, panel_x + 32.0f, cur_y + 12.0f, pos_str, rank_col, 1.1f);

        zero_ui_draw_text(&gui->ui, panel_x + 85.0f, cur_y + 12.0f, gui->podium[i].driver_name, rank_col, 1.0f);
        zero_ui_draw_text(&gui->ui, panel_x + 225.0f, cur_y + 12.0f, gui->podium[i].car_name, vec4(0.85f, 0.88f, 0.95f, 1.0f), 0.95f);

        char tot_str[32];
        format_lap_time(gui->podium[i].total_time, tot_str, sizeof(tot_str));
        zero_ui_draw_text(&gui->ui, panel_x + 375.0f, cur_y + 12.0f, tot_str, vec4(0.90f, 0.92f, 0.98f, 1.0f), 0.95f);

        char best_str[32];
        format_lap_time(gui->podium[i].best_lap, best_str, sizeof(best_str));
        zero_ui_draw_text(&gui->ui, panel_x + 505.0f, cur_y + 12.0f, best_str, vec4(0.85f, 0.75f, 0.20f, 1.0f), 0.95f);

        cur_y += 46.0f;
    }

    /* Buttons */
    float btn_w = 200.0f;
    float btn_h = 38.0f;
    float nav_y = panel_y + panel_h + 18.0f;

    if (zero_ui_button(&gui->ui, screen_w * 0.5f - btn_w - 15.0f, nav_y, btn_w, btn_h, "RESTART RACE")) {
        gui->menu_beep_triggered = true;
        gui->restart_requested = true;
        gui->countdown_timer = 3.0f;
        gui->prev_countdown_timer = 3.0f;
        gui->state = ZERO_STATE_COUNTDOWN;
    }

    if (zero_ui_button(&gui->ui, screen_w * 0.5f + 15.0f, nav_y, btn_w, btn_h, "CONTINUE TO MENU")) {
        gui->menu_beep_triggered = true;
        gui->state = ZERO_STATE_MAIN_MENU;
    }
}

/* --------------------------------------------------------------------------
 * Main Per-Frame Orchestrator
 * -------------------------------------------------------------------------- */

void zero_game_ui_render(ZeroGameUI *gui, const ZeroGameTelemetry *telem,
                         float screen_w, float screen_h,
                         float mouse_x, float mouse_y, bool mouse_down, float dt) {
    if (!gui) return;

    /* Clear per-frame sound triggers */
    gui->menu_beep_triggered = false;
    gui->countdown_red_triggered = false;
    gui->countdown_green_triggered = false;

    zero_ui_begin(&gui->ui, screen_w, screen_h, mouse_x, mouse_y, mouse_down);

    /* Update Countdown state timing & sound cues */
    if (gui->state == ZERO_STATE_COUNTDOWN) {
        float old_t = gui->countdown_timer;
        gui->countdown_timer -= dt;
        float new_t = gui->countdown_timer;

        /* Red sound cues on integer crossing 3, 2, 1 */
        if (old_t >= 3.0f && new_t < 3.0f) gui->countdown_red_triggered = true;
        if (old_t >= 2.0f && new_t < 2.0f) gui->countdown_red_triggered = true;
        if (old_t >= 1.0f && new_t < 1.0f) gui->countdown_red_triggered = true;

        /* Green chime on GO! */
        if (old_t >= 0.0f && new_t < 0.0f) gui->countdown_green_triggered = true;

        /* After brief GO display (0.5s), transition to RACING */
        if (new_t <= -0.50f) {
            gui->state = ZERO_STATE_RACING;
        }
        gui->prev_countdown_timer = new_t;
    }

    /* Render current state page */
    switch (gui->state) {
        case ZERO_STATE_MAIN_MENU:
            zero_game_ui_render_main_menu(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_CAR_SELECT:
            zero_game_ui_render_car_select(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_TRACK_SELECT:
            zero_game_ui_render_track_select(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_SETTINGS:
            zero_game_ui_render_settings(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_MULTIPLAYER_MENU:
            zero_game_ui_render_multiplayer_menu(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_ROOM_LOBBY:
            zero_game_ui_render_room_lobby(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_COUNTDOWN:
            /* In countdown, render HUD behind countdown banner */
            zero_game_ui_render_hud(gui, telem, screen_w, screen_h);
            zero_game_ui_render_countdown(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_RACING:
            zero_game_ui_render_hud(gui, telem, screen_w, screen_h);
            break;

        case ZERO_STATE_PAUSED:
            /* In pause, render HUD behind pause dialog */
            zero_game_ui_render_hud(gui, telem, screen_w, screen_h);
            zero_game_ui_render_pause(gui, screen_w, screen_h);
            break;

        case ZERO_STATE_LEADERBOARD:
            zero_game_ui_render_leaderboard(gui, screen_w, screen_h);
            break;

        default:
            break;
    }

    zero_ui_end(&gui->ui);
}
