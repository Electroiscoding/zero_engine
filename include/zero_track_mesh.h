#ifndef ZERO_TRACK_MESH_H
#define ZERO_TRACK_MESH_H

#include "zero_mesh.h"
#include "zero_shader.h"
#include "zero_memory.h"
#include "zero_csm.h"
#include "zero_sky.h"
#include "zero_camera.h"
#include <stdbool.h>

#define ZERO_TRACK_MAX_RAMPS 4

typedef struct ZeroTrackRamp {
    Vec3 center;
    Vec3 forward;
    Vec3 right;
    float length;
    float half_w;
    float height;
    float exp_k;
} ZeroTrackRamp;

typedef struct ZeroTrackMeshes {
    ZeroMesh road_mesh;
    ZeroMesh curbs_mesh;
    ZeroMesh barriers_mesh;
    ZeroMesh gantry_mesh;
    ZeroMesh ramps_mesh;
    ZeroMesh terrain_mesh;
    ZeroTrackRamp ramps[ZERO_TRACK_MAX_RAMPS];
    int ramp_count;
    bool is_initialized;
} ZeroTrackMeshes;

ZeroTrackMeshes zero_track_meshes_generate(ZeroArena *arena);
ZeroTrackMeshes zero_track_meshes_generate_spline(const float (*spline)[2], int count, ZeroArena *arena);
int zero_track_generate_ramps(const float (*spline)[2], int count, ZeroTrackRamp *out_ramps, int max_ramps);
float zero_track_get_ground_height(float x, float z, Vec3 *out_normal);
void zero_track_set_active_ramps(const ZeroTrackRamp *ramps, int count);
void zero_track_meshes_draw(const ZeroTrackMeshes *meshes, ZeroShader *pbr_shader);
void zero_track_meshes_draw_shadow(const ZeroTrackMeshes *meshes, ZeroShader *shadow_shader);
void zero_track_meshes_destroy(ZeroTrackMeshes *meshes);

#endif /* ZERO_TRACK_MESH_H */
