#ifndef ZERO_SCORING_H
#define ZERO_SCORING_H

#include "zero_core.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum ZeroStuntType {
    ZERO_STUNT_NONE = 0,
    ZERO_STUNT_DRIFT_GATE,
    ZERO_STUNT_NEAR_MISS,
    ZERO_STUNT_DRAFTING,
    ZERO_STUNT_AIRTIME_FLIGHT,
    ZERO_STUNT_FLAT_SPIN_360,
    ZERO_STUNT_BARREL_ROLL_360,
    ZERO_STUNT_PERFECT_NITRO,
    ZERO_STUNT_KNOCKDOWN
} ZeroStuntType;

typedef struct ZeroStuntEvent {
    ZeroStuntType type;
    float points;
    float combo_multiplier;
    char banner_text[32];
    float display_duration_s;
} ZeroStuntEvent;

typedef struct ZeroScoringSystem {
    float total_score;
    float active_combo_multiplier;
    float combo_decay_timer;
    float current_drift_points;
    float draft_time_accum;
    int near_miss_count;
    int barrel_roll_count;
    int flat_spin_count;
    ZeroStuntEvent recent_event;
} ZeroScoringSystem;

static inline ZeroScoringSystem zero_scoring_system_create(void) {
    ZeroScoringSystem sys;
    sys.total_score = 0.0f;
    sys.active_combo_multiplier = 1.0f;
    sys.combo_decay_timer = 0.0f;
    sys.current_drift_points = 0.0f;
    sys.draft_time_accum = 0.0f;
    sys.near_miss_count = 0;
    sys.barrel_roll_count = 0;
    sys.flat_spin_count = 0;
    sys.recent_event.type = ZERO_STUNT_NONE;
    sys.recent_event.points = 0.0f;
    sys.recent_event.combo_multiplier = 1.0f;
    sys.recent_event.banner_text[0] = '\0';
    sys.recent_event.display_duration_s = 0.0f;
    return sys;
}

static inline void zero_scoring_trigger_stunt(
    ZeroScoringSystem *sys,
    ZeroStuntType type,
    float base_points,
    const char *label
) {
    if (!sys) return;
    sys->combo_decay_timer = 3.5f; // 3.5s window to chain next stunt
    if (sys->active_combo_multiplier < 5.0f) {
        sys->active_combo_multiplier += 0.25f;
    }
    float awarded = base_points * sys->active_combo_multiplier;
    sys->total_score += awarded;

    sys->recent_event.type = type;
    sys->recent_event.points = awarded;
    sys->recent_event.combo_multiplier = sys->active_combo_multiplier;
    sys->recent_event.display_duration_s = 2.0f;

    int idx = 0;
    if (label) {
        while (label[idx] && idx < 31) {
            sys->recent_event.banner_text[idx] = label[idx];
            idx++;
        }
    }
    sys->recent_event.banner_text[idx] = '\0';

    if (type == ZERO_STUNT_NEAR_MISS) sys->near_miss_count++;
    if (type == ZERO_STUNT_BARREL_ROLL_360) sys->barrel_roll_count++;
    if (type == ZERO_STUNT_FLAT_SPIN_360) sys->flat_spin_count++;
}

static inline void zero_scoring_update(ZeroScoringSystem *sys, float dt) {
    if (!sys || dt <= 0.0f) return;
    if (sys->combo_decay_timer > 0.0f) {
        sys->combo_decay_timer -= dt;
        if (sys->combo_decay_timer <= 0.0f) {
            sys->combo_decay_timer = 0.0f;
            sys->active_combo_multiplier = 1.0f; // Reset combo multiplier on timeout
        }
    }
    if (sys->recent_event.display_duration_s > 0.0f) {
        sys->recent_event.display_duration_s -= dt;
        if (sys->recent_event.display_duration_s <= 0.0f) {
            sys->recent_event.display_duration_s = 0.0f;
            sys->recent_event.type = ZERO_STUNT_NONE;
        }
    }
}

#ifdef __cplusplus
}
#endif

#endif // ZERO_SCORING_H
