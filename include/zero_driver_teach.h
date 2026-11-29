#ifndef ZERO_DRIVER_TEACH_H
#define ZERO_DRIVER_TEACH_H

#include "zero_core.h"
#include "zero_math.h"
#include "zero_track_spline.h"
#include <stdint.h>
#include <stdbool.h>

#define ZERO_TEACH_MAX_NODES ZERO_TRACK_SPLINE_COUNT

// Deterministic telemetry slice captured at each spline node of the circuit
typedef struct ZeroDriverTelemetryNode {
    float lateral_offset;   // Driver's chosen racing line offset (-6m to +6m from centerline)
    float speed_ms;         // Driver's entry/apex speed (m/s)
    float throttle;         // Average throttle applied
    float brake;            // Average brake applied
    float steer;            // Normalized steering input (-1 to +1)
    uint32_t sample_count;  // Running accumulation count for moving average
} ZeroDriverTelemetryNode;

// Persistent running profile accumulated across all completed laps and sessions
typedef struct ZeroDriverProfile {
    ZeroDriverTelemetryNode nodes[ZERO_TEACH_MAX_NODES];
    uint32_t total_laps_recorded;
    bool has_data;
} ZeroDriverProfile;

// Initialize or load driver telemetry profile from disk
void zero_driver_profile_init(ZeroDriverProfile *prof);
void zero_driver_profile_load(ZeroDriverProfile *prof, const char *filepath);
void zero_driver_profile_save(const ZeroDriverProfile *prof, const char *filepath);

// Live telemetry recording: called every physics tick during player driving
typedef struct ZeroLiveLapRecorder {
    float node_accum_offset[ZERO_TEACH_MAX_NODES];
    float node_accum_speed[ZERO_TEACH_MAX_NODES];
    float node_accum_throttle[ZERO_TEACH_MAX_NODES];
    float node_accum_brake[ZERO_TEACH_MAX_NODES];
    float node_accum_steer[ZERO_TEACH_MAX_NODES];
    uint32_t node_samples[ZERO_TEACH_MAX_NODES];
    int current_lap;
} ZeroLiveLapRecorder;

void zero_live_recorder_init(ZeroLiveLapRecorder *rec);
void zero_live_recorder_record(ZeroLiveLapRecorder *rec, int nearest_node, float lat_offset, float speed_ms, float throttle, float brake, float steer);
void zero_live_recorder_commit_lap(ZeroLiveLapRecorder *rec, ZeroDriverProfile *prof);

// Deterministic AI Execution: Replaces neural nets by querying the driver's averaged telemetry modified by car personality
typedef struct ZeroCarPersonalityModifiers {
    float speed_scale;       // E.g. 1.05 for Apex Predator, 0.98 for Precision, 1.02 for Drift
    float offset_bias;       // Lateral line bias (inside attack vs outside sweep)
    float aggression;        // Brake lateness factor
    float drift_tendency;    // Power oversteer tendency
} ZeroCarPersonalityModifiers;

void zero_driver_get_target(const ZeroDriverProfile *prof,
                            int node_idx,
                            const ZeroCarPersonalityModifiers *mods,
                            float *out_lat_offset,
                            float *out_target_speed,
                            float *out_throttle,
                            float *out_brake,
                            float *out_steer);

#endif // ZERO_DRIVER_TEACH_H
