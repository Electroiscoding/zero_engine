#include "zero_driver_teach.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

void zero_driver_profile_init(ZeroDriverProfile *prof) {
    if (!prof) return;
    memset(prof, 0, sizeof(*prof));
    prof->total_laps_recorded = 0;
    prof->has_data = false;

    // Seed baseline racing line with smooth natural values until player laps are recorded
    for (int i = 0; i < ZERO_TEACH_MAX_NODES; ++i) {
        prof->nodes[i].lateral_offset = 0.0f;
        prof->nodes[i].speed_ms = 45.0f;
        prof->nodes[i].throttle = 0.85f;
        prof->nodes[i].brake = 0.0f;
        prof->nodes[i].steer = 0.0f;
        prof->nodes[i].sample_count = 1;
    }
}

void zero_driver_profile_load(ZeroDriverProfile *prof, const char *filepath) {
    if (!prof || !filepath) return;
    FILE *f = fopen(filepath, "rb");
    if (!f) {
        zero_driver_profile_init(prof);
        return;
    }
    size_t read_bytes = fread(prof, 1, sizeof(*prof), f);
    fclose(f);
    if (read_bytes != sizeof(*prof) || prof->total_laps_recorded == 0) {
        zero_driver_profile_init(prof);
    } else {
        prof->has_data = true;
    }
}

void zero_driver_profile_save(const ZeroDriverProfile *prof, const char *filepath) {
    if (!prof || !filepath) return;
    FILE *f = fopen(filepath, "wb");
    if (!f) return;
    fwrite(prof, 1, sizeof(*prof), f);
    fclose(f);
}

void zero_live_recorder_init(ZeroLiveLapRecorder *rec) {
    if (!rec) return;
    memset(rec, 0, sizeof(*rec));
    rec->current_lap = 0;
}

void zero_live_recorder_record(ZeroLiveLapRecorder *rec,
                               int nearest_node,
                               float lat_offset,
                               float speed_ms,
                               float throttle,
                               float brake,
                               float steer) {
    if (!rec || nearest_node < 0 || nearest_node >= ZERO_TEACH_MAX_NODES) return;

    rec->node_accum_offset[nearest_node] += lat_offset;
    rec->node_accum_speed[nearest_node] += speed_ms;
    rec->node_accum_throttle[nearest_node] += throttle;
    rec->node_accum_brake[nearest_node] += brake;
    rec->node_accum_steer[nearest_node] += steer;
    rec->node_samples[nearest_node]++;
}

void zero_live_recorder_commit_lap(ZeroLiveLapRecorder *rec, ZeroDriverProfile *prof) {
    if (!rec || !prof) return;

    prof->total_laps_recorded++;
    prof->has_data = true;

    for (int i = 0; i < ZERO_TEACH_MAX_NODES; ++i) {
        if (rec->node_samples[i] > 0) {
            float lap_offset   = rec->node_accum_offset[i]   / (float)rec->node_samples[i];
            float lap_speed    = rec->node_accum_speed[i]    / (float)rec->node_samples[i];
            float lap_throttle = rec->node_accum_throttle[i] / (float)rec->node_samples[i];
            float lap_brake    = rec->node_accum_brake[i]    / (float)rec->node_samples[i];
            float lap_steer    = rec->node_accum_steer[i]    / (float)rec->node_samples[i];

            if (prof->total_laps_recorded == 1) {
                // First lap: direct store
                prof->nodes[i].lateral_offset = lap_offset;
                prof->nodes[i].speed_ms       = lap_speed;
                prof->nodes[i].throttle       = lap_throttle;
                prof->nodes[i].brake          = lap_brake;
                prof->nodes[i].steer          = lap_steer;
            } else {
                // Hyper-fast adaptive learning: rapid convergence (50% blend per lap, 70% for faster apex speed)
                float alpha_general = 0.50f;
                float alpha_speed = (lap_speed > prof->nodes[i].speed_ms) ? 0.70f : 0.40f;

                prof->nodes[i].lateral_offset += (lap_offset   - prof->nodes[i].lateral_offset) * alpha_general;
                prof->nodes[i].speed_ms       += (lap_speed    - prof->nodes[i].speed_ms)       * alpha_speed;
                prof->nodes[i].throttle       += (lap_throttle - prof->nodes[i].throttle)       * alpha_general;
                prof->nodes[i].brake          += (lap_brake    - prof->nodes[i].brake)          * alpha_general;
                prof->nodes[i].steer          += (lap_steer    - prof->nodes[i].steer)          * alpha_general;
            }
            prof->nodes[i].sample_count++;
        }
    }

    // Reset buffer for next lap
    memset(rec->node_accum_offset, 0, sizeof(rec->node_accum_offset));
    memset(rec->node_accum_speed, 0, sizeof(rec->node_accum_speed));
    memset(rec->node_accum_throttle, 0, sizeof(rec->node_accum_throttle));
    memset(rec->node_accum_brake, 0, sizeof(rec->node_accum_brake));
    memset(rec->node_accum_steer, 0, sizeof(rec->node_accum_steer));
    memset(rec->node_samples, 0, sizeof(rec->node_samples));
}

void zero_driver_get_target(const ZeroDriverProfile *prof,
                            int node_idx,
                            const ZeroCarPersonalityModifiers *mods,
                            float *out_lat_offset,
                            float *out_target_speed,
                            float *out_throttle,
                            float *out_brake,
                            float *out_steer) {
    if (!prof || node_idx < 0 || node_idx >= ZERO_TEACH_MAX_NODES) return;

    const ZeroDriverTelemetryNode *node = &prof->nodes[node_idx];
    float speed_scale = mods ? mods->speed_scale : 1.0f;
    float offset_bias = mods ? mods->offset_bias : 0.0f;
    float aggression  = mods ? mods->aggression  : 1.0f;

    if (out_lat_offset) {
        float lat = node->lateral_offset + offset_bias;
        if (lat < -4.5f) lat = -4.5f;
        if (lat > 4.5f) lat = 4.5f;
        *out_lat_offset = lat;
    }

    if (out_target_speed) {
        *out_target_speed = fmaxf(12.0f, node->speed_ms * speed_scale);
    }

    if (out_throttle) {
        float th = node->throttle * speed_scale;
        *out_throttle = fminf(1.0f, fmaxf(0.0f, th));
    }

    if (out_brake) {
        // Higher aggression brakes slightly later / harder
        float br = (node->brake > 0.05f) ? (node->brake * aggression) : 0.0f;
        *out_brake = fminf(1.0f, fmaxf(0.0f, br));
    }

    if (out_steer) {
        *out_steer = fminf(1.0f, fmaxf(-1.0f, node->steer));
    }
}
