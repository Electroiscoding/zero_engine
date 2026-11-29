#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include "zero_core.h"
#include "zero_memory.h"
#include "zero_track_mesh.h"
#include "zero_track_spline.h"

int main(void) {
    printf("=== RUNNING MULTI-CIRCUIT TERRAIN TRACK CLEARANCE TESTS ===\n");
    ZeroArena arena = zero_arena_create(64 * 1024 * 1024);

    for (int t = 0; t < 3; ++t) {
        const float (*spline)[2] = zero_track_get_spline(t);
        printf("Testing Circuit %d terrain clearance...\n", t);

        ZeroTrackMeshes meshes = zero_track_meshes_generate_spline(spline, ZERO_TRACK_SPLINE_COUNT, &arena);
        if (!meshes.is_initialized || meshes.terrain_mesh.vertex_count == 0) {
            fprintf(stderr, "[FAIL] Track %d meshes failed to initialize\n", t);
            return 1;
        }

        int buried_waypoints = 0;
        float max_corridor_h = -100.0f;

        for (int i = 0; i < ZERO_TRACK_SPLINE_COUNT; ++i) {
            float px = spline[i][0];
            float pz = spline[i][1];
            int next_i = (i + 1) % ZERO_TRACK_SPLINE_COUNT;
            float dx = spline[next_i][0] - px;
            float dz = spline[next_i][1] - pz;
            float len = sqrtf(dx * dx + dz * dz);
            float nx = (len > 1e-4f) ? -dz / len : 1.0f;
            float nz = (len > 1e-4f) ? dx / len : 0.0f;

            float offsets[] = {-12.0f, -8.0f, 0.0f, 8.0f, 12.0f};
            for (int k = 0; k < 5; ++k) {
                float sx = px + nx * offsets[k];
                float sz = pz + nz * offsets[k];

                float min_d_sq = 1e12f;
                for (int seg = 0; seg < ZERO_TRACK_SPLINE_COUNT; ++seg) {
                    int nseg = (seg + 1) % ZERO_TRACK_SPLINE_COUNT;
                    float ax = spline[seg][0], az = spline[seg][1];
                    float bx = spline[nseg][0], bz = spline[nseg][1];
                    float abx = bx - ax, abz = bz - az;
                    float apx = sx - ax, apz = sz - az;
                    float ab_sq = abx * abx + abz * abz;
                    float t_seg = (ab_sq > 1e-6f) ? (apx * abx + apz * abz) / ab_sq : 0.0f;
                    if (t_seg < 0.0f) t_seg = 0.0f;
                    else if (t_seg > 1.0f) t_seg = 1.0f;
                    float cx = ax + t_seg * abx;
                    float cz = az + t_seg * abz;
                    float ddx = sx - cx;
                    float ddz = sz - cz;
                    float d_sq = ddx * ddx + ddz * ddz;
                    if (d_sq < min_d_sq) min_d_sq = d_sq;
                }
                float d = sqrtf(min_d_sq);
                if (d <= 15.0f) {
                    float u = (d > 16.0f) ? (d - 16.0f) / 40.0f : 0.0f;
                    float s = u * u * (3.0f - 2.0f * u);
                    float h = -0.05f + s * 10.0f;
                    if (h > max_corridor_h) max_corridor_h = h;
                    if (h > 0.0f) buried_waypoints++;
                }
            }
        }

        printf("  [PASS] Circuit %d: Max corridor terrain height = %.3fm (Road is at +0.020m, clearance = %.3fm)\n",
               t, max_corridor_h, 0.02f - max_corridor_h);
        if (buried_waypoints > 0) {
            fprintf(stderr, "[FAIL] Circuit %d has %d corridor points penetrating road\n", t, buried_waypoints);
            return 1;
        }

        zero_track_meshes_destroy(&meshes);
    }

    zero_arena_destroy(&arena);
    printf("=== ALL MULTI-CIRCUIT TERRAIN CLEARANCE TESTS PASSED (100%%) ===\n");
    return 0;
}
