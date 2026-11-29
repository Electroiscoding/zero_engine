#include "zero_track_mesh.h"
#include "zero_track_spline.h"
#include "zero_gl_loader.h"
#include "zero_obj.h"
#include <math.h>
#include <string.h>

static void add_box(ZeroVertex *vertices, uint32_t *indices,
                    uint32_t *v_count, uint32_t *i_count,
                    Vec3 min_p, Vec3 max_p) {
    uint32_t base_v = *v_count;
    uint32_t base_i = *i_count;

    static const Vec3 face_normals[6] = {
        { 0.0f,  0.0f,  1.0f}, /* +Z Front */
        { 0.0f,  0.0f, -1.0f}, /* -Z Back */
        {-1.0f,  0.0f,  0.0f}, /* -X Left */
        { 1.0f,  0.0f,  0.0f}, /* +X Right */
        { 0.0f,  1.0f,  0.0f}, /* +Y Top */
        { 0.0f, -1.0f,  0.0f}  /* -Y Bottom */
    };

    float x0 = min_p.x, y0 = min_p.y, z0 = min_p.z;
    float x1 = max_p.x, y1 = max_p.y, z1 = max_p.z;

    float corners[6][4][3] = {
        {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}, /* +Z */
        {{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}, /* -Z */
        {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}, /* -X */
        {{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}, /* +X */
        {{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}, /* +Y */
        {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}  /* -Y */
    };

    static const Vec2 uvs[4] = {
        {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}
    };

    for (int face = 0; face < 6; ++face) {
        uint32_t face_base = base_v + (uint32_t)(face * 4);
        for (int v = 0; v < 4; ++v) {
            vertices[face_base + v].pos = vec3(corners[face][v][0], corners[face][v][1], corners[face][v][2]);
            vertices[face_base + v].normal = face_normals[face];
            vertices[face_base + v].uv = uvs[v];
        }

        indices[base_i + face * 6 + 0] = face_base + 0;
        indices[base_i + face * 6 + 1] = face_base + 1;
        indices[base_i + face * 6 + 2] = face_base + 2;
        indices[base_i + face * 6 + 3] = face_base + 0;
        indices[base_i + face * 6 + 4] = face_base + 2;
        indices[base_i + face * 6 + 5] = face_base + 3;
    }

    *v_count += 24;
    *i_count += 36;
}

static ZeroTrackRamp s_active_ramps[ZERO_TRACK_MAX_RAMPS];
static int s_active_ramp_count = 0;

int zero_track_generate_ramps(const float (*spline)[2], int count, ZeroTrackRamp *out_ramps, int max_ramps) {
    if (!spline || count <= 0 || !out_ramps || max_ramps <= 0) return 0;

    const int N = count;
    const int SUBDIVS = 16;
    const int TOTAL_SEGS = N * SUBDIVS;
    int ramp_rings[2] = { TOTAL_SEGS / 4, (TOTAL_SEGS * 3) / 4 };
    int num_to_gen = max_ramps < 2 ? max_ramps : 2;

    for (int rmp = 0; rmp < num_to_gen; ++rmp) {
        int r = ramp_rings[rmp];
        int seg = (r / SUBDIVS) % N;
        int sub = r % SUBDIVS;
        float t = (float)sub / (float)SUBDIVS;

        int p_idx0 = (seg - 1 + N) % N;
        int p_idx1 = seg;
        int p_idx2 = (seg + 1) % N;
        int p_idx3 = (seg + 2) % N;

        float p0x = spline[p_idx0][0], p0z = spline[p_idx0][1];
        float p1x = spline[p_idx1][0], p1z = spline[p_idx1][1];
        float p2x = spline[p_idx2][0], p2z = spline[p_idx2][1];
        float p3x = spline[p_idx3][0], p3z = spline[p_idx3][1];

        float t2 = t * t;
        float t3 = t2 * t;

        float px = 0.5f * ((2.0f * p1x) + (-p0x + p2x) * t + (2.0f * p0x - 5.0f * p1x + 4.0f * p2x - p3x) * t2 + (-p0x + 3.0f * p1x - 3.0f * p2x + p3x) * t3);
        float pz = 0.5f * ((2.0f * p1z) + (-p0z + p2z) * t + (2.0f * p0z - 5.0f * p1z + 4.0f * p2z - p3z) * t2 + (-p0z + 3.0f * p1z - 3.0f * p2z + p3z) * t3);

        float tx = 0.5f * ((-p0x + p2x) + 2.0f * (2.0f * p0x - 5.0f * p1x + 4.0f * p2x - p3x) * t + 3.0f * (-p0x + 3.0f * p1x - 3.0f * p2x + p3x) * t2);
        float tz = 0.5f * ((-p0z + p2z) + 2.0f * (2.0f * p0z - 5.0f * p1z + 4.0f * p2z - p3z) * t + 3.0f * (-p0z + 3.0f * p1z - 3.0f * p2z + p3z) * t2);

        float t_len = sqrtf(tx * tx + tz * tz);
        if (t_len > 1e-6f) {
            tx /= t_len;
            tz /= t_len;
        }

        float rx = tz;
        float rz = -tx;

        out_ramps[rmp].center = vec3(px, 0.0f, pz);
        out_ramps[rmp].forward = vec3(tx, 0.0f, tz);
        out_ramps[rmp].right = vec3(rx, 0.0f, rz);
        out_ramps[rmp].length = 14.0f;
        out_ramps[rmp].half_w = 3.6f;
        out_ramps[rmp].height = 2.2f;
        out_ramps[rmp].exp_k = 2.4f;
    }

    return num_to_gen;
}

void zero_track_set_active_ramps(const ZeroTrackRamp *ramps, int count) {
    if (count > ZERO_TRACK_MAX_RAMPS) count = ZERO_TRACK_MAX_RAMPS;
    if (count < 0) count = 0;
    s_active_ramp_count = count;
    if (ramps && count > 0) {
        memcpy(s_active_ramps, ramps, (size_t)count * sizeof(ZeroTrackRamp));
    }
}

static const float s_ramp_deck_samples[17] = {
    0.0000f, 0.1021f, 0.1581f, 0.2288f,
    0.3050f, 0.3906f, 0.4069f, 0.4189f,
    0.6897f, 0.7641f, 0.9493f, 1.1325f,
    1.1968f, 1.6561f, 1.7466f, 2.1027f,
    2.2000f
};

int zero_track_get_active_track(void);

float zero_track_get_ground_height(float x, float z, Vec3 *out_normal) {
    if (out_normal) {
        *out_normal = vec3(0.0f, 1.0f, 0.0f);
    }

    if (s_active_ramp_count == 0) {
        int cur_t = zero_track_get_active_track();
        s_active_ramp_count = zero_track_generate_ramps(zero_track_get_spline(cur_t),
                                                        ZERO_TRACK_SPLINE_COUNT,
                                                        s_active_ramps,
                                                        ZERO_TRACK_MAX_RAMPS);
    }

    for (int i = 0; i < s_active_ramp_count; ++i) {
        const ZeroTrackRamp *rmp = &s_active_ramps[i];
        float dx = x - rmp->center.x;
        float dz = z - rmp->center.z;

        float d_fwd = dx * rmp->forward.x + dz * rmp->forward.z;
        float d_rgt = dx * rmp->right.x + dz * rmp->right.z;

        float half_l = rmp->length * 0.5f;
        const float eps = 0.05f;
        if (fabsf(d_rgt) <= (rmp->half_w + eps) && d_fwd >= (-half_l - eps) && d_fwd <= (half_l + eps)) {
            float u = (d_fwd + half_l) / rmp->length;
            if (u < 0.0f) u = 0.0f;
            if (u > 1.0f) u = 1.0f;

            float f_idx = u * 16.0f;
            int idx = (int)f_idx;
            if (idx < 0) idx = 0;
            if (idx > 15) idx = 15;
            float t = f_idx - (float)idx;

            float y0 = s_ramp_deck_samples[idx];
            float y1 = s_ramp_deck_samples[idx + 1];
            float y = y0 + (y1 - y0) * t;

            if (out_normal) {
                float seg_len = rmp->length / 16.0f;
                float slope = (y1 - y0) / seg_len;
                Vec3 n = vec3(-rmp->forward.x * slope, 1.0f, -rmp->forward.z * slope);
                *out_normal = vec3_normalize(n);
            }
            return y;
        }
    }

    return 0.0f;
}

ZeroTrackMeshes zero_track_meshes_generate_spline(const float (*spline)[2], int count, ZeroArena *arena) {
    ZeroTrackMeshes meshes;
    memset(&meshes, 0, sizeof(meshes));

    if (!spline || count <= 0) return meshes;

    bool created_local_arena = false;
    ZeroArena local_arena;
    if (!arena) {
        local_arena = zero_arena_create(16 * 1024 * 1024);
        arena = &local_arena;
        created_local_arena = true;
    }

    const int N = count;
    const int SUBDIVS = 16;
    const int TOTAL_SEGS = N * SUBDIVS;
    const int rings = TOTAL_SEGS + 1;

    /* 1. Calculate Catmull-Rom interpolated positions, tangents, normals, and arc length for 481 rings */
    float *cum_dist = (float *)zero_arena_alloc(arena, rings * sizeof(float), 16);
    float (*ring_pos)[2] = (float (*)[2])zero_arena_alloc(arena, rings * sizeof(float[2]), 16);
    float (*ring_norm)[2] = (float (*)[2])zero_arena_alloc(arena, rings * sizeof(float[2]), 16);

    cum_dist[0] = 0.0f;
    for (int r = 0; r < rings; ++r) {
        int seg = (r / SUBDIVS) % N;
        int sub = r % SUBDIVS;
        float t = (float)sub / (float)SUBDIVS;

        int p_idx0 = (seg - 1 + N) % N;
        int p_idx1 = seg;
        int p_idx2 = (seg + 1) % N;
        int p_idx3 = (seg + 2) % N;

        float p0x = spline[p_idx0][0], p0z = spline[p_idx0][1];
        float p1x = spline[p_idx1][0], p1z = spline[p_idx1][1];
        float p2x = spline[p_idx2][0], p2z = spline[p_idx2][1];
        float p3x = spline[p_idx3][0], p3z = spline[p_idx3][1];

        float t2 = t * t;
        float t3 = t2 * t;

        float px = 0.5f * ((2.0f * p1x) + (-p0x + p2x) * t + (2.0f * p0x - 5.0f * p1x + 4.0f * p2x - p3x) * t2 + (-p0x + 3.0f * p1x - 3.0f * p2x + p3x) * t3);
        float pz = 0.5f * ((2.0f * p1z) + (-p0z + p2z) * t + (2.0f * p0z - 5.0f * p1z + 4.0f * p2z - p3z) * t2 + (-p0z + 3.0f * p1z - 3.0f * p2z + p3z) * t3);

        float tx = 0.5f * ((-p0x + p2x) + 2.0f * (2.0f * p0x - 5.0f * p1x + 4.0f * p2x - p3x) * t + 3.0f * (-p0x + 3.0f * p1x - 3.0f * p2x + p3x) * t2);
        float tz = 0.5f * ((-p0z + p2z) + 2.0f * (2.0f * p0z - 5.0f * p1z + 4.0f * p2z - p3z) * t + 3.0f * (-p0z + 3.0f * p1z - 3.0f * p2z + p3z) * t2);

        float t_len = sqrtf(tx * tx + tz * tz);
        if (t_len > 1e-6f) {
            tx /= t_len;
            tz /= t_len;
        }

        ring_pos[r][0] = px;
        ring_pos[r][1] = pz;
        ring_norm[r][0] = -tz; /* Left normal */
        ring_norm[r][1] = tx;

        if (r > 0) {
            float ddx = px - ring_pos[r - 1][0];
            float ddz = pz - ring_pos[r - 1][1];
            cum_dist[r] = cum_dist[r - 1] + sqrtf(ddx * ddx + ddz * ddz);
        }
    }

    /* 2. Generate High-Poly Tessellated Road Mesh (Cambered Asphalt, 8 quads/slice, W = 16.0m) */
    {
        const int SLICES = 8; /* 8 lateral subdivisions for smooth crowning curve */
        const int VERTS_PER_RING = SLICES + 1;
        ZeroMeshData road_data;
        road_data.vertex_count = (uint32_t)(rings * VERTS_PER_RING);
        road_data.index_count = (uint32_t)(TOTAL_SEGS * SLICES * 6);
        road_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, road_data.vertex_count * sizeof(ZeroVertex), 64);
        road_data.indices = (uint32_t *)zero_arena_alloc(arena, road_data.index_count * sizeof(uint32_t), 64);

        if (road_data.vertices && road_data.indices) {
            const float half_w = ZERO_TRACK_WIDTH * 0.5f; /* 8.0m */
            for (int r = 0; r < rings; ++r) {
                float px = ring_pos[r][0];
                float pz = ring_pos[r][1];
                float nx = ring_norm[r][0];
                float nz = ring_norm[r][1];
                float s = cum_dist[r];

                for (int col = 0; col <= SLICES; ++col) {
                    float u = (float)col / (float)SLICES;
                    float lateral_offset = (0.5f - u) * (2.0f * half_w);
                    /* Road Surface: +0.02m elevation matching track curbs and ramp entrance flushness */
                    float crown_y = 0.02f;

                    uint32_t v_idx = (uint32_t)(r * VERTS_PER_RING + col);
                    road_data.vertices[v_idx].pos = vec3(px + nx * lateral_offset, crown_y, pz + nz * lateral_offset);
                    road_data.vertices[v_idx].normal = vec3(0.0f, 1.0f, 0.0f);
                    road_data.vertices[v_idx].uv = vec2(u, s / 4.0f);
                }
            }

            uint32_t i_idx = 0;
            for (int i = 0; i < TOTAL_SEGS; ++i) {
                for (int col = 0; col < SLICES; ++col) {
                    uint32_t v0 = (uint32_t)(i * VERTS_PER_RING + col);
                    uint32_t v1 = (uint32_t)(i * VERTS_PER_RING + col + 1);
                    uint32_t v2 = (uint32_t)((i + 1) * VERTS_PER_RING + col);
                    uint32_t v3 = (uint32_t)((i + 1) * VERTS_PER_RING + col + 1);

                    road_data.indices[i_idx++] = v0;
                    road_data.indices[i_idx++] = v2;
                    road_data.indices[i_idx++] = v1;
                    road_data.indices[i_idx++] = v1;
                    road_data.indices[i_idx++] = v2;
                    road_data.indices[i_idx++] = v3;
                }
            }

            meshes.road_mesh = zero_mesh_upload(&road_data);
        }
    }

    /* 3. Generate Curbs Mesh (Alternating red/white rumble strips, W = 1.6m, h = 0.08m) */
    {
        ZeroMeshData curbs_data;
        curbs_data.vertex_count = (uint32_t)(rings * 6);
        curbs_data.index_count = (uint32_t)(TOTAL_SEGS * 24); /* 4 quads * 6 = 24 indices per segment */
        curbs_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, curbs_data.vertex_count * sizeof(ZeroVertex), 64);
        curbs_data.indices = (uint32_t *)zero_arena_alloc(arena, curbs_data.index_count * sizeof(uint32_t), 64);

        if (curbs_data.vertices && curbs_data.indices) {
            const float half_w = ZERO_TRACK_WIDTH * 0.5f;
            const float curb_w = 1.6f;
            const float curb_h = 0.08f;

            for (int r = 0; r < rings; ++r) {
                float px = ring_pos[r][0];
                float pz = ring_pos[r][1];
                float nx = ring_norm[r][0];
                float nz = ring_norm[r][1];
                float s = cum_dist[r];

                uint32_t base_v = (uint32_t)(r * 6);

                /* Left Curb Top surface normal */
                Vec3 l_top_n = vec3_normalize(vec3(-nx * 0.06f, 1.6f, -nz * 0.06f));
                Vec3 l_lip_n = vec3(nx, 0.0f, nz);

                /* 0: Left curb inner (flush with road edge) */
                curbs_data.vertices[base_v + 0].pos = vec3(px + nx * half_w, 0.02f, pz + nz * half_w);
                curbs_data.vertices[base_v + 0].normal = l_top_n;
                curbs_data.vertices[base_v + 0].uv = vec2(0.0f, s / 2.0f);

                /* 1: Left curb outer top */
                curbs_data.vertices[base_v + 1].pos = vec3(px + nx * (half_w + curb_w), curb_h, pz + nz * (half_w + curb_w));
                curbs_data.vertices[base_v + 1].normal = l_top_n;
                curbs_data.vertices[base_v + 1].uv = vec2(1.0f, s / 2.0f);

                /* 2: Left curb outer bottom lip */
                curbs_data.vertices[base_v + 2].pos = vec3(px + nx * (half_w + curb_w), 0.00f, pz + nz * (half_w + curb_w));
                curbs_data.vertices[base_v + 2].normal = l_lip_n;
                curbs_data.vertices[base_v + 2].uv = vec2(1.0f, s / 2.0f);

                /* Right Curb Top surface normal */
                Vec3 r_top_n = vec3_normalize(vec3(nx * 0.06f, 1.6f, nz * 0.06f));
                Vec3 r_lip_n = vec3(-nx, 0.0f, -nz);

                /* 3: Right curb inner */
                curbs_data.vertices[base_v + 3].pos = vec3(px - nx * half_w, 0.02f, pz - nz * half_w);
                curbs_data.vertices[base_v + 3].normal = r_top_n;
                curbs_data.vertices[base_v + 3].uv = vec2(0.0f, s / 2.0f);

                /* 4: Right curb outer top */
                curbs_data.vertices[base_v + 4].pos = vec3(px - nx * (half_w + curb_w), curb_h, pz - nz * (half_w + curb_w));
                curbs_data.vertices[base_v + 4].normal = r_top_n;
                curbs_data.vertices[base_v + 4].uv = vec2(1.0f, s / 2.0f);

                /* 5: Right curb outer bottom lip */
                curbs_data.vertices[base_v + 5].pos = vec3(px - nx * (half_w + curb_w), 0.00f, pz - nz * (half_w + curb_w));
                curbs_data.vertices[base_v + 5].normal = r_lip_n;
                curbs_data.vertices[base_v + 5].uv = vec2(1.0f, s / 2.0f);
            }

            for (int i = 0; i < TOTAL_SEGS; ++i) {
                uint32_t r0 = (uint32_t)(i * 6);
                uint32_t r1 = (uint32_t)((i + 1) * 6);
                uint32_t i_base = (uint32_t)(i * 24);

                /* Left curb top quad: r0+0, r1+0, r0+1, r1+1 */
                curbs_data.indices[i_base + 0] = r0 + 0;
                curbs_data.indices[i_base + 1] = r1 + 0;
                curbs_data.indices[i_base + 2] = r0 + 1;
                curbs_data.indices[i_base + 3] = r0 + 1;
                curbs_data.indices[i_base + 4] = r1 + 0;
                curbs_data.indices[i_base + 5] = r1 + 1;

                /* Left curb lip quad: r0+1, r1+1, r0+2, r1+2 */
                curbs_data.indices[i_base + 6]  = r0 + 1;
                curbs_data.indices[i_base + 7]  = r1 + 1;
                curbs_data.indices[i_base + 8]  = r0 + 2;
                curbs_data.indices[i_base + 9]  = r0 + 2;
                curbs_data.indices[i_base + 10] = r1 + 1;
                curbs_data.indices[i_base + 11] = r1 + 2;

                /* Right curb top quad: r0+4, r1+4, r0+3, r1+3 */
                curbs_data.indices[i_base + 12] = r0 + 4;
                curbs_data.indices[i_base + 13] = r1 + 4;
                curbs_data.indices[i_base + 14] = r0 + 3;
                curbs_data.indices[i_base + 15] = r0 + 3;
                curbs_data.indices[i_base + 16] = r1 + 4;
                curbs_data.indices[i_base + 17] = r1 + 3;

                /* Right curb lip quad: r0+5, r1+5, r0+4, r1+4 */
                curbs_data.indices[i_base + 18] = r0 + 5;
                curbs_data.indices[i_base + 19] = r1 + 5;
                curbs_data.indices[i_base + 20] = r0 + 4;
                curbs_data.indices[i_base + 21] = r0 + 4;
                curbs_data.indices[i_base + 22] = r1 + 5;
                curbs_data.indices[i_base + 23] = r1 + 4;
            }

            meshes.curbs_mesh = zero_mesh_upload(&curbs_data);
        }
    }

    /* 4. Generate Armco Barriers Mesh (W-Beam galvanized steel rails, offset = 11.0m) */
    {
        ZeroMeshData barrier_data;
        barrier_data.vertex_count = (uint32_t)(rings * 6);
        barrier_data.index_count = (uint32_t)(TOTAL_SEGS * 24); /* 4 quads * 6 = 24 indices */
        barrier_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, barrier_data.vertex_count * sizeof(ZeroVertex), 64);
        barrier_data.indices = (uint32_t *)zero_arena_alloc(arena, barrier_data.index_count * sizeof(uint32_t), 64);

        if (barrier_data.vertices && barrier_data.indices) {
            const float bar_d = ZERO_TRACK_BARRIER_DIST; /* 11.0m */
            const float y_bot = 0.15f;
            const float y_mid = 0.60f;
            const float y_top = 1.05f;
            const float crease = 0.08f; /* Protrusion toward road */

            for (int r = 0; r < rings; ++r) {
                float px = ring_pos[r][0];
                float pz = ring_pos[r][1];
                float nx = ring_norm[r][0];
                float nz = ring_norm[r][1];
                float s = cum_dist[r];

                uint32_t base_v = (uint32_t)(r * 6);

                /* Left barrier: faces toward -N (inward to road) */
                Vec3 l_norm = vec3(-nx, 0.0f, -nz);
                barrier_data.vertices[base_v + 0].pos = vec3(px + nx * bar_d, y_bot, pz + nz * bar_d);
                barrier_data.vertices[base_v + 0].normal = l_norm;
                barrier_data.vertices[base_v + 0].uv = vec2(0.0f, s / 2.0f);

                barrier_data.vertices[base_v + 1].pos = vec3(px + nx * (bar_d - crease), y_mid, pz + nz * (bar_d - crease));
                barrier_data.vertices[base_v + 1].normal = l_norm;
                barrier_data.vertices[base_v + 1].uv = vec2(0.5f, s / 2.0f);

                barrier_data.vertices[base_v + 2].pos = vec3(px + nx * bar_d, y_top, pz + nz * bar_d);
                barrier_data.vertices[base_v + 2].normal = l_norm;
                barrier_data.vertices[base_v + 2].uv = vec2(1.0f, s / 2.0f);

                /* Right barrier: faces toward +N (inward to road) */
                Vec3 r_norm = vec3(nx, 0.0f, nz);
                barrier_data.vertices[base_v + 3].pos = vec3(px - nx * bar_d, y_bot, pz - nz * bar_d);
                barrier_data.vertices[base_v + 3].normal = r_norm;
                barrier_data.vertices[base_v + 3].uv = vec2(0.0f, s / 2.0f);

                barrier_data.vertices[base_v + 4].pos = vec3(px - nx * (bar_d - crease), y_mid, pz - nz * (bar_d - crease));
                barrier_data.vertices[base_v + 4].normal = r_norm;
                barrier_data.vertices[base_v + 4].uv = vec2(0.5f, s / 2.0f);

                barrier_data.vertices[base_v + 5].pos = vec3(px - nx * bar_d, y_top, pz - nz * bar_d);
                barrier_data.vertices[base_v + 5].normal = r_norm;
                barrier_data.vertices[base_v + 5].uv = vec2(1.0f, s / 2.0f);
            }

            for (int i = 0; i < TOTAL_SEGS; ++i) {
                uint32_t r0 = (uint32_t)(i * 6);
                uint32_t r1 = (uint32_t)((i + 1) * 6);
                uint32_t i_base = (uint32_t)(i * 24);

                /* Left barrier bottom panel (r0+0 -> r0+1) */
                barrier_data.indices[i_base + 0] = r0 + 0;
                barrier_data.indices[i_base + 1] = r0 + 1;
                barrier_data.indices[i_base + 2] = r1 + 0;
                barrier_data.indices[i_base + 3] = r1 + 0;
                barrier_data.indices[i_base + 4] = r0 + 1;
                barrier_data.indices[i_base + 5] = r1 + 1;

                /* Left barrier top panel (r0+1 -> r0+2) */
                barrier_data.indices[i_base + 6]  = r0 + 1;
                barrier_data.indices[i_base + 7]  = r0 + 2;
                barrier_data.indices[i_base + 8]  = r1 + 1;
                barrier_data.indices[i_base + 9]  = r1 + 1;
                barrier_data.indices[i_base + 10] = r0 + 2;
                barrier_data.indices[i_base + 11] = r1 + 2;

                /* Right barrier bottom panel (r0+3 -> r0+4) */
                barrier_data.indices[i_base + 12] = r0 + 3;
                barrier_data.indices[i_base + 13] = r1 + 3;
                barrier_data.indices[i_base + 14] = r0 + 4;
                barrier_data.indices[i_base + 15] = r0 + 4;
                barrier_data.indices[i_base + 16] = r1 + 3;
                barrier_data.indices[i_base + 17] = r1 + 4;

                /* Right barrier top panel (r0+4 -> r0+5) */
                barrier_data.indices[i_base + 18] = r0 + 4;
                barrier_data.indices[i_base + 19] = r1 + 4;
                barrier_data.indices[i_base + 20] = r0 + 5;
                barrier_data.indices[i_base + 21] = r0 + 5;
                barrier_data.indices[i_base + 22] = r1 + 4;
                barrier_data.indices[i_base + 23] = r1 + 5;
            }

            meshes.barriers_mesh = zero_mesh_upload(&barrier_data);
        }
    }


        /* 5. Generate Start/Finish Overhead Gantry (near x ~ 145-164) */
    {
        /* 3 cuboids: Left Pillar, Right Pillar, Overhead Crossbar = 3 * 24 = 72 verts, 3 * 36 = 108 indices */
        ZeroMeshData gantry_data;
        gantry_data.vertex_count = 72;
        gantry_data.index_count = 108;
        gantry_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, gantry_data.vertex_count * sizeof(ZeroVertex), 64);
        gantry_data.indices = (uint32_t *)zero_arena_alloc(arena, gantry_data.index_count * sizeof(uint32_t), 64);

        if (gantry_data.vertices && gantry_data.indices) {
            uint32_t v_curr = 0;
            uint32_t i_curr = 0;

            /* Left Pillar: x in [145.35, 146.35], y in [0.0, 6.5], z in [-4.1, -3.1] */
            add_box(gantry_data.vertices, gantry_data.indices, &v_curr, &i_curr,
                    vec3(145.35f, 0.0f, -4.1f), vec3(146.35f, 6.5f, -3.1f));

            /* Right Pillar: x in [163.34, 164.34], y in [0.0, 6.5], z in [-4.8, -3.8] */
            add_box(gantry_data.vertices, gantry_data.indices, &v_curr, &i_curr,
                    vec3(163.34f, 0.0f, -4.8f), vec3(164.34f, 6.5f, -3.8f));

            /* Overhead Crossbar: x in [145.35, 164.34], y in [5.2, 6.5], z in [-4.3, -3.6] */
            add_box(gantry_data.vertices, gantry_data.indices, &v_curr, &i_curr,
                    vec3(145.35f, 5.2f, -4.3f), vec3(164.34f, 6.5f, -3.6f));

            meshes.gantry_mesh = zero_mesh_upload(&gantry_data);
        }
    }

    /* 6. Generate 3D Stunt Jump Ramps along the Circuit */
    {
        meshes.ramp_count = zero_track_generate_ramps(spline, count, meshes.ramps, ZERO_TRACK_MAX_RAMPS);

        ZeroMeshData base_ramp = zero_obj_parse_file("assets/models/ramp_real.obj", arena);

        if (base_ramp.vertex_count > 0 && base_ramp.index_count > 0) {
            ZeroMeshData ramp_data;
            ramp_data.vertex_count = (uint32_t)(meshes.ramp_count * base_ramp.vertex_count);
            ramp_data.index_count = (uint32_t)(meshes.ramp_count * base_ramp.index_count);
            ramp_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, ramp_data.vertex_count * sizeof(ZeroVertex), 64);
            ramp_data.indices = (uint32_t *)zero_arena_alloc(arena, ramp_data.index_count * sizeof(uint32_t), 64);

            if (ramp_data.vertices && ramp_data.indices) {
                uint32_t rv_curr = 0;
                uint32_t ri_curr = 0;

                for (int rmp = 0; rmp < meshes.ramp_count; ++rmp) {
                    const ZeroTrackRamp *ramp = &meshes.ramps[rmp];
                    Vec3 F = ramp->forward;
                    Vec3 R = ramp->right;
                    Vec3 Up = vec3(0.0f, 1.0f, 0.0f);
                    Vec3 center = ramp->center;
                    uint32_t base_v = rv_curr;

                    for (uint32_t v = 0; v < base_ramp.vertex_count; ++v) {
                        Vec3 lp = base_ramp.vertices[v].pos;
                        Vec3 ln = base_ramp.vertices[v].normal;
                        Vec2 uv = base_ramp.vertices[v].uv;

                        /* Transform local model coordinates to world space */
                        Vec3 wp = vec3_add(center, vec3_add(
                            vec3_scale(R, lp.x),
                            vec3_add(vec3_scale(Up, lp.y + 0.02f), vec3_scale(F, lp.z))
                        ));

                        Vec3 wn = vec3_normalize(vec3_add(
                            vec3_scale(R, ln.x),
                            vec3_add(vec3_scale(Up, ln.y), vec3_scale(F, ln.z))
                        ));

                        ramp_data.vertices[rv_curr++] = (ZeroVertex){ wp, wn, uv };
                    }

                    for (uint32_t idx = 0; idx < base_ramp.index_count; ++idx) {
                        ramp_data.indices[ri_curr++] = base_v + base_ramp.indices[idx];
                    }
                }

                ramp_data.vertex_count = rv_curr;
                ramp_data.index_count = ri_curr;
                meshes.ramps_mesh = zero_mesh_upload(&ramp_data);
            }
        } else {
            /* Procedural Fallback if assets/models/ramp_real.obj is not available */
            const int SLICES = 16;
            const int VERTS_PER_RAMP = (SLICES + 1) * 3 + (SLICES + 1) * 2 + (SLICES + 1) * 2 + 4 + 4;
            const int INDICES_PER_RAMP = SLICES * 2 * 6 + SLICES * 6 + SLICES * 6 + 6 + 6;

            ZeroMeshData ramp_data;
            ramp_data.vertex_count = (uint32_t)(meshes.ramp_count * VERTS_PER_RAMP);
            ramp_data.index_count = (uint32_t)(meshes.ramp_count * INDICES_PER_RAMP);
            ramp_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, ramp_data.vertex_count * sizeof(ZeroVertex), 64);
            ramp_data.indices = (uint32_t *)zero_arena_alloc(arena, ramp_data.index_count * sizeof(uint32_t), 64);

            if (ramp_data.vertices && ramp_data.indices) {
                uint32_t rv_curr = 0;
                uint32_t ri_curr = 0;

                for (int rmp = 0; rmp < meshes.ramp_count; ++rmp) {
                    const ZeroTrackRamp *ramp = &meshes.ramps[rmp];
                    Vec3 F = ramp->forward;
                    Vec3 R = ramp->right;
                    float L = ramp->length;
                    float half_w = ramp->half_w;
                    float H = ramp->height;
                    float exp_k = ramp->exp_k;
                    float denom = expf(exp_k) - 1.0f;

                    uint32_t deck_base_v = rv_curr;
                    for (int s = 0; s <= SLICES; ++s) {
                        float u = (float)s / (float)SLICES;
                        float y = H * (expf(exp_k * u) - 1.0f) / denom;
                        float dy_du = H * (exp_k * expf(exp_k * u)) / denom;
                        float slope = dy_du / L;
                        Vec3 norm = vec3_normalize(vec3(-F.x * slope, 1.0f, -F.z * slope));

                        float fwd_dist = (u - 0.5f) * L;
                        Vec3 slice_center = vec3_add(ramp->center, vec3_scale(F, fwd_dist));
                        slice_center.y += y + 0.02f;

                        for (int c = 0; c < 3; ++c) {
                            float w_frac = (float)c * 0.5f;
                            float w_off = (w_frac - 0.5f) * 2.0f * half_w;
                            Vec3 pos = vec3_add(slice_center, vec3_scale(R, w_off));
                            ramp_data.vertices[rv_curr++] = (ZeroVertex){ pos, norm, vec2(w_frac, u) };
                        }
                    }

                    for (int s = 0; s < SLICES; ++s) {
                        for (int c = 0; c < 2; ++c) {
                            uint32_t i0 = deck_base_v + (uint32_t)(s * 3 + c);
                            uint32_t i1 = deck_base_v + (uint32_t)((s + 1) * 3 + c);
                            uint32_t i2 = deck_base_v + (uint32_t)((s + 1) * 3 + (c + 1));
                            uint32_t i3 = deck_base_v + (uint32_t)(s * 3 + (c + 1));

                            ramp_data.indices[ri_curr++] = i0;
                            ramp_data.indices[ri_curr++] = i1;
                            ramp_data.indices[ri_curr++] = i2;

                            ramp_data.indices[ri_curr++] = i0;
                            ramp_data.indices[ri_curr++] = i2;
                            ramp_data.indices[ri_curr++] = i3;
                        }
                    }

                    uint32_t lskirt_base_v = rv_curr;
                    Vec3 l_norm = vec3_scale(R, -1.0f);
                    for (int s = 0; s <= SLICES; ++s) {
                        float u = (float)s / (float)SLICES;
                        float y = H * (expf(exp_k * u) - 1.0f) / denom;
                        float fwd_dist = (u - 0.5f) * L;
                        Vec3 slice_center = vec3_add(ramp->center, vec3_scale(F, fwd_dist));
                        Vec3 bot_pos = vec3_add(slice_center, vec3_scale(R, -half_w));
                        bot_pos.y = 0.00f;
                        Vec3 top_pos = vec3_add(slice_center, vec3_scale(R, -half_w));
                        top_pos.y += y + 0.02f;

                        ramp_data.vertices[rv_curr++] = (ZeroVertex){ bot_pos, l_norm, vec2(u, 0.0f) };
                        ramp_data.vertices[rv_curr++] = (ZeroVertex){ top_pos, l_norm, vec2(u, 1.0f) };
                    }

                    for (int s = 0; s < SLICES; ++s) {
                        uint32_t b0 = lskirt_base_v + (uint32_t)(s * 2 + 0);
                        uint32_t t0 = lskirt_base_v + (uint32_t)(s * 2 + 1);
                        uint32_t b1 = lskirt_base_v + (uint32_t)((s + 1) * 2 + 0);
                        uint32_t t1 = lskirt_base_v + (uint32_t)((s + 1) * 2 + 1);

                        ramp_data.indices[ri_curr++] = b0;
                        ramp_data.indices[ri_curr++] = b1;
                        ramp_data.indices[ri_curr++] = t1;

                        ramp_data.indices[ri_curr++] = b0;
                        ramp_data.indices[ri_curr++] = t1;
                        ramp_data.indices[ri_curr++] = t0;
                    }

                    uint32_t rskirt_base_v = rv_curr;
                    Vec3 r_norm = R;
                    for (int s = 0; s <= SLICES; ++s) {
                        float u = (float)s / (float)SLICES;
                        float y = H * (expf(exp_k * u) - 1.0f) / denom;
                        float fwd_dist = (u - 0.5f) * L;
                        Vec3 slice_center = vec3_add(ramp->center, vec3_scale(F, fwd_dist));
                        Vec3 bot_pos = vec3_add(slice_center, vec3_scale(R, half_w));
                        bot_pos.y = 0.00f;
                        Vec3 top_pos = vec3_add(slice_center, vec3_scale(R, half_w));
                        top_pos.y += y + 0.02f;

                        ramp_data.vertices[rv_curr++] = (ZeroVertex){ bot_pos, r_norm, vec2(u, 0.0f) };
                        ramp_data.vertices[rv_curr++] = (ZeroVertex){ top_pos, r_norm, vec2(u, 1.0f) };
                    }

                    for (int s = 0; s < SLICES; ++s) {
                        uint32_t b0 = rskirt_base_v + (uint32_t)(s * 2 + 0);
                        uint32_t t0 = rskirt_base_v + (uint32_t)(s * 2 + 1);
                        uint32_t b1 = rskirt_base_v + (uint32_t)((s + 1) * 2 + 0);
                        uint32_t t1 = rskirt_base_v + (uint32_t)((s + 1) * 2 + 1);

                        ramp_data.indices[ri_curr++] = b0;
                        ramp_data.indices[ri_curr++] = t0;
                        ramp_data.indices[ri_curr++] = t1;

                        ramp_data.indices[ri_curr++] = b0;
                        ramp_data.indices[ri_curr++] = t1;
                        ramp_data.indices[ri_curr++] = b1;
                    }

                    uint32_t back_base_v = rv_curr;
                    Vec3 back_norm = F;
                    Vec3 crest_center = vec3_add(ramp->center, vec3_scale(F, 0.5f * L));
                    Vec3 cr_bot_r = vec3_add(crest_center, vec3_scale(R, half_w));
                    cr_bot_r.y = 0.00f;
                    Vec3 cr_bot_l = vec3_add(crest_center, vec3_scale(R, -half_w));
                    cr_bot_l.y = 0.00f;
                    Vec3 cr_top_l = vec3_add(crest_center, vec3_scale(R, -half_w));
                    cr_top_l.y += H + 0.02f;
                    Vec3 cr_top_r = vec3_add(crest_center, vec3_scale(R, half_w));
                    cr_top_r.y += H + 0.02f;

                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_bot_r, back_norm, vec2(1.0f, 0.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_bot_l, back_norm, vec2(0.0f, 0.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_top_l, back_norm, vec2(0.0f, 1.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_top_r, back_norm, vec2(1.0f, 1.0f) };

                    ramp_data.indices[ri_curr++] = back_base_v + 0;
                    ramp_data.indices[ri_curr++] = back_base_v + 1;
                    ramp_data.indices[ri_curr++] = back_base_v + 2;

                    ramp_data.indices[ri_curr++] = back_base_v + 0;
                    ramp_data.indices[ri_curr++] = back_base_v + 2;
                    ramp_data.indices[ri_curr++] = back_base_v + 3;

                    uint32_t bot_base_v = rv_curr;
                    Vec3 bot_norm = vec3(0.0f, -1.0f, 0.0f);
                    Vec3 entry_center = vec3_add(ramp->center, vec3_scale(F, -0.5f * L));
                    Vec3 en_bot_l = vec3_add(entry_center, vec3_scale(R, -half_w));
                    en_bot_l.y = 0.00f;
                    Vec3 en_bot_r = vec3_add(entry_center, vec3_scale(R, half_w));
                    en_bot_r.y = 0.00f;

                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ en_bot_l, bot_norm, vec2(0.0f, 0.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ en_bot_r, bot_norm, vec2(1.0f, 0.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_bot_r, bot_norm, vec2(1.0f, 1.0f) };
                    ramp_data.vertices[rv_curr++] = (ZeroVertex){ cr_bot_l, bot_norm, vec2(0.0f, 1.0f) };

                    ramp_data.indices[ri_curr++] = bot_base_v + 0;
                    ramp_data.indices[ri_curr++] = bot_base_v + 1;
                    ramp_data.indices[ri_curr++] = bot_base_v + 2;

                    ramp_data.indices[ri_curr++] = bot_base_v + 0;
                    ramp_data.indices[ri_curr++] = bot_base_v + 2;
                    ramp_data.indices[ri_curr++] = bot_base_v + 3;
                }

                ramp_data.vertex_count = rv_curr;
                ramp_data.index_count = ri_curr;
                meshes.ramps_mesh = zero_mesh_upload(&ramp_data);
            }
        }
    }

    /* 6. Generate Seamless Organic Terrain Mesh Fitted Specifically to this Circuit Spline */
    {
        float min_x = spline[0][0], max_x = spline[0][0];
        float min_z = spline[0][1], max_z = spline[0][1];
        for (int i = 1; i < count; ++i) {
            if (spline[i][0] < min_x) min_x = spline[i][0];
            if (spline[i][0] > max_x) max_x = spline[i][0];
            if (spline[i][1] < min_z) min_z = spline[i][1];
            if (spline[i][1] > max_z) max_z = spline[i][1];
        }

        const float MARGIN = 180.0f;
        min_x -= MARGIN;
        max_x += MARGIN;
        min_z -= MARGIN;
        max_z += MARGIN;

        const int TNX = 140;
        const int TNZ = 140;
        const float dx = (max_x - min_x) / (float)(TNX - 1);
        const float dz = (max_z - min_z) / (float)(TNZ - 1);

        float *height_map = (float *)zero_arena_alloc(arena, (size_t)(TNX * TNZ) * sizeof(float), 16);
        if (height_map) {
            const float TRACK_CORRIDOR = 16.0f;

            for (int ix = 0; ix < TNX; ++ix) {
                float x_g = min_x + (float)ix * dx;
                for (int iz = 0; iz < TNZ; ++iz) {
                    float z_g = min_z + (float)iz * dz;

                    float min_d_sq = 1e12f;
                    for (int seg = 0; seg < count; ++seg) {
                        int next_seg = (seg + 1) % count;
                        float ax = spline[seg][0], az = spline[seg][1];
                        float bx = spline[next_seg][0], bz = spline[next_seg][1];
                        float abx = bx - ax, abz = bz - az;
                        float apx = x_g - ax, apz = z_g - az;
                        float ab_sq = abx * abx + abz * abz;
                        float t_seg = (ab_sq > 1e-6f) ? (apx * abx + apz * abz) / ab_sq : 0.0f;
                        if (t_seg < 0.0f) t_seg = 0.0f;
                        else if (t_seg > 1.0f) t_seg = 1.0f;

                        float cx = ax + t_seg * abx;
                        float cz = az + t_seg * abz;
                        float ddx = x_g - cx;
                        float ddz = z_g - cz;
                        float d_sq = ddx * ddx + ddz * ddz;
                        if (d_sq < min_d_sq) min_d_sq = d_sq;
                    }

                    float d = sqrtf(min_d_sq);
                    float h = -0.05f;
                    if (d > TRACK_CORRIDOR) {
                        float u = (d - TRACK_CORRIDOR) / 40.0f;
                        if (u > 1.0f) u = 1.0f;
                        float s = u * u * (3.0f - 2.0f * u);
                        float noise = 2.4f * sinf(x_g * 0.032f) * cosf(z_g * 0.032f) +
                                      1.2f * sinf(x_g * 0.065f + z_g * 0.048f);
                        h = -0.05f + s * (9.5f + noise);
                        if (h < -0.05f) h = -0.05f;
                    }
                    height_map[ix * TNZ + iz] = h;
                }
            }

            ZeroMeshData terrain_data;
            terrain_data.vertex_count = (uint32_t)(TNX * TNZ);
            terrain_data.index_count = (uint32_t)((TNX - 1) * (TNZ - 1) * 6);
            terrain_data.vertices = (ZeroVertex *)zero_arena_alloc(arena, terrain_data.vertex_count * sizeof(ZeroVertex), 64);
            terrain_data.indices = (uint32_t *)zero_arena_alloc(arena, terrain_data.index_count * sizeof(uint32_t), 64);

            if (terrain_data.vertices && terrain_data.indices) {
                for (int ix = 0; ix < TNX; ++ix) {
                    float x_g = min_x + (float)ix * dx;
                    int ix_prev = (ix > 0) ? ix - 1 : 0;
                    int ix_next = (ix < TNX - 1) ? ix + 1 : TNX - 1;

                    for (int iz = 0; iz < TNZ; ++iz) {
                        float z_g = min_z + (float)iz * dz;
                        float y_g = height_map[ix * TNZ + iz];

                        int iz_prev = (iz > 0) ? iz - 1 : 0;
                        int iz_next = (iz < TNZ - 1) ? iz + 1 : TNZ - 1;

                        float denom_x = (float)(ix_next - ix_prev) * dx;
                        float denom_z = (float)(iz_next - iz_prev) * dz;
                        float dh_dx = (denom_x > 1e-4f) ? (height_map[ix_next * TNZ + iz] - height_map[ix_prev * TNZ + iz]) / denom_x : 0.0f;
                        float dh_dz = (denom_z > 1e-4f) ? (height_map[ix * TNZ + iz_next] - height_map[ix * TNZ + iz_prev]) / denom_z : 0.0f;

                        Vec3 norm = vec3_normalize(vec3(-dh_dx, 1.0f, -dh_dz));
                        uint32_t v_idx = (uint32_t)(ix * TNZ + iz);
                        terrain_data.vertices[v_idx].pos = vec3(x_g, y_g, z_g);
                        terrain_data.vertices[v_idx].normal = norm;
                        terrain_data.vertices[v_idx].uv = vec2(x_g * 0.04f, z_g * 0.04f);
                    }
                }

                uint32_t i_idx = 0;
                for (int ix = 0; ix < TNX - 1; ++ix) {
                    for (int iz = 0; iz < TNZ - 1; ++iz) {
                        uint32_t v00 = (uint32_t)(ix * TNZ + iz);
                        uint32_t v10 = (uint32_t)((ix + 1) * TNZ + iz);
                        uint32_t v01 = (uint32_t)(ix * TNZ + (iz + 1));
                        uint32_t v11 = (uint32_t)((ix + 1) * TNZ + (iz + 1));

                        terrain_data.indices[i_idx++] = v00;
                        terrain_data.indices[i_idx++] = v10;
                        terrain_data.indices[i_idx++] = v01;

                        terrain_data.indices[i_idx++] = v01;
                        terrain_data.indices[i_idx++] = v10;
                        terrain_data.indices[i_idx++] = v11;
                    }
                }

                meshes.terrain_mesh = zero_mesh_upload(&terrain_data);
            }
        }
    }

    if (created_local_arena) {
        zero_arena_destroy(&local_arena);
    }

    meshes.is_initialized = true;
    return meshes;
}

ZeroTrackMeshes zero_track_meshes_generate(ZeroArena *arena) {
    return zero_track_meshes_generate_spline(g_track_spline, ZERO_TRACK_SPLINE_COUNT, arena);
}

void zero_track_meshes_draw(const ZeroTrackMeshes *meshes, ZeroShader *pbr_shader) {
    if (!meshes || !meshes->is_initialized) {
        return;
    }
    if (!zgl.glBindVertexArray) {
        return;
    }

    if (pbr_shader && pbr_shader->is_valid) {
        zero_shader_bind(pbr_shader);
        zero_shader_set_mat4(pbr_shader, "u_model", mat4_identity());
    }

    zero_mesh_draw(&meshes->road_mesh);
    zero_mesh_draw(&meshes->curbs_mesh);
    zero_mesh_draw(&meshes->barriers_mesh);
    zero_mesh_draw(&meshes->gantry_mesh);
    zero_mesh_draw(&meshes->ramps_mesh);
}

void zero_track_meshes_draw_shadow(const ZeroTrackMeshes *meshes, ZeroShader *shadow_shader) {
    if (!meshes || !meshes->is_initialized) {
        return;
    }
    if (!zgl.glBindVertexArray) {
        return;
    }

    if (shadow_shader && shadow_shader->is_valid) {
        zero_shader_bind(shadow_shader);
        zero_shader_set_mat4(shadow_shader, "u_model", mat4_identity());
    }

    zero_mesh_draw(&meshes->road_mesh);
    zero_mesh_draw(&meshes->curbs_mesh);
    zero_mesh_draw(&meshes->barriers_mesh);
    zero_mesh_draw(&meshes->gantry_mesh);
    zero_mesh_draw(&meshes->ramps_mesh);
}

void zero_track_meshes_destroy(ZeroTrackMeshes *meshes) {
    if (!meshes || !meshes->is_initialized) {
        return;
    }
    zero_mesh_destroy(&meshes->road_mesh);
    zero_mesh_destroy(&meshes->curbs_mesh);
    zero_mesh_destroy(&meshes->barriers_mesh);
    zero_mesh_destroy(&meshes->gantry_mesh);
    zero_mesh_destroy(&meshes->ramps_mesh);
    zero_mesh_destroy(&meshes->terrain_mesh);
    meshes->is_initialized = false;
}
