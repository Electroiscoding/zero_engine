#include "zero_ragdoll.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

#ifndef ZERO_PI
#define ZERO_PI 3.14159265358979323846f
#endif

static float randf_range(float min_val, float max_val) {
    float r = (float)rand() / (float)RAND_MAX;
    return min_val + r * (max_val - min_val);
}

void zero_humanoid_init(ZeroHumanoid *human, Vec3 spawn_pos, float yaw, bool is_robot) {
    if (!human) return;
    memset(human, 0, sizeof(*human));
    human->state = ZERO_HUMANOID_IDLE;
    human->is_robot = is_robot;
    human->spawn_pos = spawn_pos;
    human->spawn_yaw = yaw;
    human->bounding_radius = 1.8f;

    // Bone Dimensions & Masses
    human->bones[ZERO_BONE_HEAD].mass = 4.5f;
    human->bones[ZERO_BONE_HEAD].radius = 0.15f;
    human->bones[ZERO_BONE_HEAD].half_size = vec3(0.12f, 0.15f, 0.12f);

    human->bones[ZERO_BONE_TORSO].mass = 28.0f;
    human->bones[ZERO_BONE_TORSO].radius = 0.28f;
    human->bones[ZERO_BONE_TORSO].half_size = vec3(0.24f, 0.28f, 0.14f);

    human->bones[ZERO_BONE_PELVIS].mass = 16.0f;
    human->bones[ZERO_BONE_PELVIS].radius = 0.22f;
    human->bones[ZERO_BONE_PELVIS].half_size = vec3(0.20f, 0.14f, 0.14f);

    human->bones[ZERO_BONE_UPPER_ARM_L].mass = 3.5f;
    human->bones[ZERO_BONE_UPPER_ARM_L].radius = 0.08f;
    human->bones[ZERO_BONE_UPPER_ARM_L].half_size = vec3(0.08f, 0.16f, 0.08f);

    human->bones[ZERO_BONE_FOREARM_L].mass = 2.5f;
    human->bones[ZERO_BONE_FOREARM_L].radius = 0.07f;
    human->bones[ZERO_BONE_FOREARM_L].half_size = vec3(0.07f, 0.15f, 0.07f);

    human->bones[ZERO_BONE_UPPER_ARM_R].mass = 3.5f;
    human->bones[ZERO_BONE_UPPER_ARM_R].radius = 0.08f;
    human->bones[ZERO_BONE_UPPER_ARM_R].half_size = vec3(0.08f, 0.16f, 0.08f);

    human->bones[ZERO_BONE_FOREARM_R].mass = 2.5f;
    human->bones[ZERO_BONE_FOREARM_R].radius = 0.07f;
    human->bones[ZERO_BONE_FOREARM_R].half_size = vec3(0.07f, 0.15f, 0.07f);

    human->bones[ZERO_BONE_THIGH_L].mass = 9.0f;
    human->bones[ZERO_BONE_THIGH_L].radius = 0.11f;
    human->bones[ZERO_BONE_THIGH_L].half_size = vec3(0.10f, 0.22f, 0.10f);

    human->bones[ZERO_BONE_SHIN_L].mass = 5.5f;
    human->bones[ZERO_BONE_SHIN_L].radius = 0.09f;
    human->bones[ZERO_BONE_SHIN_L].half_size = vec3(0.08f, 0.22f, 0.08f);

    human->bones[ZERO_BONE_THIGH_R].mass = 9.0f;
    human->bones[ZERO_BONE_THIGH_R].radius = 0.11f;
    human->bones[ZERO_BONE_THIGH_R].half_size = vec3(0.10f, 0.22f, 0.10f);

    human->bones[ZERO_BONE_SHIN_R].mass = 5.5f;
    human->bones[ZERO_BONE_SHIN_R].radius = 0.09f;
    human->bones[ZERO_BONE_SHIN_R].half_size = vec3(0.08f, 0.22f, 0.08f);

    for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
        human->bones[i].inv_mass = 1.0f / human->bones[i].mass;
        human->bones[i].rot = quat_identity();
    }

    // Articulated Skeleton Distance Constraints
    int c = 0;
    #define ADD_CONSTRAINT(b1, b2, dist, stiff) do { \
        if (c < ZERO_RAGDOLL_MAX_CONSTRAINTS) { \
            human->constraints[c].bone_a = (b1); \
            human->constraints[c].bone_b = (b2); \
            human->constraints[c].target_dist = (dist); \
            human->constraints[c].stiffness = (stiff); \
            c++; \
        } \
    } while(0)

    ADD_CONSTRAINT(ZERO_BONE_HEAD, ZERO_BONE_TORSO, 0.38f, 0.95f);
    ADD_CONSTRAINT(ZERO_BONE_TORSO, ZERO_BONE_PELVIS, 0.38f, 0.95f);

    ADD_CONSTRAINT(ZERO_BONE_TORSO, ZERO_BONE_UPPER_ARM_L, 0.32f, 0.92f);
    ADD_CONSTRAINT(ZERO_BONE_UPPER_ARM_L, ZERO_BONE_FOREARM_L, 0.32f, 0.92f);

    ADD_CONSTRAINT(ZERO_BONE_TORSO, ZERO_BONE_UPPER_ARM_R, 0.32f, 0.92f);
    ADD_CONSTRAINT(ZERO_BONE_UPPER_ARM_R, ZERO_BONE_FOREARM_R, 0.32f, 0.92f);

    ADD_CONSTRAINT(ZERO_BONE_PELVIS, ZERO_BONE_THIGH_L, 0.34f, 0.95f);
    ADD_CONSTRAINT(ZERO_BONE_THIGH_L, ZERO_BONE_SHIN_L, 0.44f, 0.95f);

    ADD_CONSTRAINT(ZERO_BONE_PELVIS, ZERO_BONE_THIGH_R, 0.34f, 0.95f);
    ADD_CONSTRAINT(ZERO_BONE_THIGH_R, ZERO_BONE_SHIN_R, 0.44f, 0.95f);

    // Cross-body structural stability constraints (prevents folding)
    ADD_CONSTRAINT(ZERO_BONE_UPPER_ARM_L, ZERO_BONE_UPPER_ARM_R, 0.55f, 0.85f);
    ADD_CONSTRAINT(ZERO_BONE_THIGH_L, ZERO_BONE_THIGH_R, 0.36f, 0.85f);
    ADD_CONSTRAINT(ZERO_BONE_HEAD, ZERO_BONE_PELVIS, 0.74f, 0.80f);
    ADD_CONSTRAINT(ZERO_BONE_UPPER_ARM_L, ZERO_BONE_PELVIS, 0.58f, 0.75f);
    ADD_CONSTRAINT(ZERO_BONE_UPPER_ARM_R, ZERO_BONE_PELVIS, 0.58f, 0.75f);
    #undef ADD_CONSTRAINT

    human->constraint_count = c;
    zero_humanoid_reset(human);
}

void zero_humanoid_reset(ZeroHumanoid *human) {
    if (!human) return;
    human->state = ZERO_HUMANOID_IDLE;
    human->air_time = 0.0f;
    human->settle_timer = 0.0f;
    human->walk_phase = 0.0f;

    float cy = cosf(human->spawn_yaw);
    float sy = sinf(human->spawn_yaw);

    // Define upright bone offsets relative to spawn position
    Vec3 base_offsets[ZERO_RAGDOLL_BONE_COUNT] = {
        {  0.00f, 1.70f,  0.00f }, // HEAD
        {  0.00f, 1.34f,  0.00f }, // TORSO
        {  0.00f, 0.96f,  0.00f }, // PELVIS
        { -0.28f, 1.28f,  0.00f }, // UPPER_ARM_L
        { -0.32f, 0.96f,  0.00f }, // FOREARM_L
        {  0.28f, 1.28f,  0.00f }, // UPPER_ARM_R
        {  0.32f, 0.96f,  0.00f }, // FOREARM_R
        { -0.16f, 0.68f,  0.00f }, // THIGH_L
        { -0.16f, 0.24f,  0.00f }, // SHIN_L
        {  0.16f, 0.68f,  0.00f }, // THIGH_R
        {  0.16f, 0.24f,  0.00f }  // SHIN_R
    };

    Quat rot = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), human->spawn_yaw);

    for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
        Vec3 off = base_offsets[i];
        float rx = off.x * cy + off.z * sy;
        float rz = -off.x * sy + off.z * cy;
        Vec3 p = vec3(human->spawn_pos.x + rx, human->spawn_pos.y + off.y, human->spawn_pos.z + rz);

        human->bones[i].pos = p;
        human->bones[i].prev_pos = p;
        human->bones[i].vel = vec3(0.0f, 0.0f, 0.0f);
        human->bones[i].ang_vel = vec3(0.0f, 0.0f, 0.0f);
        human->bones[i].rot = rot;
    }

    human->center_pos = vec3_add(human->spawn_pos, vec3(0.0f, 1.0f, 0.0f));
}

void zero_humanoid_update(ZeroHumanoid *human, float dt) {
    if (!human) return;
    if (dt <= 0.0f) return;
    if (dt > 0.05f) dt = 0.05f;

    if (human->state == ZERO_HUMANOID_IDLE) {
        human->walk_phase += dt * 2.8f;
        float cy = cosf(human->spawn_yaw);
        float sy = sinf(human->spawn_yaw);

        // Animated idle weight-shifting & scanning motion
        float sway = sinf(human->walk_phase) * 0.04f;
        float bob = fabsf(cosf(human->walk_phase)) * 0.02f;
        float arm_swing = sinf(human->walk_phase) * 0.08f;

        Vec3 base_offsets[ZERO_RAGDOLL_BONE_COUNT] = {
            {  sway * 0.5f, 1.70f + bob,  0.00f }, // HEAD
            {  sway,        1.34f + bob,  0.00f }, // TORSO
            {  sway * 0.8f, 0.96f + bob,  0.00f }, // PELVIS
            { -0.28f,       1.28f + bob,  arm_swing }, // UPPER_ARM_L
            { -0.32f,       0.96f + bob,  arm_swing * 1.5f }, // FOREARM_L
            {  0.28f,       1.28f + bob, -arm_swing }, // UPPER_ARM_R
            {  0.32f,       0.96f + bob, -arm_swing * 1.5f }, // FOREARM_R
            { -0.16f,       0.68f + bob, -sway * 0.5f }, // THIGH_L
            { -0.16f,       0.24f,        0.00f }, // SHIN_L
            {  0.16f,       0.68f + bob,  sway * 0.5f }, // THIGH_R
            {  0.16f,       0.24f,        0.00f }  // SHIN_R
        };

        Quat rot = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), human->spawn_yaw);

        for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
            Vec3 off = base_offsets[i];
            float rx = off.x * cy + off.z * sy;
            float rz = -off.x * sy + off.z * cy;
            Vec3 p = vec3(human->spawn_pos.x + rx, human->spawn_pos.y + off.y, human->spawn_pos.z + rz);

            human->bones[i].pos = p;
            human->bones[i].prev_pos = p;
            human->bones[i].vel = vec3(0.0f, 0.0f, 0.0f);
            human->bones[i].rot = rot;
        }

        human->center_pos = vec3_add(human->spawn_pos, vec3(0.0f, 1.0f + bob, 0.0f));
        return;
    }

    if (human->state == ZERO_HUMANOID_RAGDOLL) {
        human->air_time += dt;

        // 4 Substeps for stable XPBD constraint resolution
        const int substeps = 4;
        float sdt = dt / (float)substeps;
        const float gravity = -18.5f;

        for (int step = 0; step < substeps; ++step) {
            // 1. Numerical Integration & Damping
            for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
                ZeroRagdollBone *b = &human->bones[i];
                b->vel.y += gravity * sdt;
                b->vel = vec3_scale(b->vel, 1.0f - 0.25f * sdt); // Air resistance
                b->pos = vec3_add(b->pos, vec3_scale(b->vel, sdt));

                // Ground Collision against track asphalt surface
                float floor_y = b->radius + 0.02f;
                if (b->pos.y <= floor_y) {
                    b->pos.y = floor_y;
                    if (b->vel.y < -1.0f) {
                        b->vel.y = -b->vel.y * 0.25f; // Ground restitution bounce
                        b->vel.x *= 0.85f;
                        b->vel.z *= 0.85f;
                    } else {
                        b->vel.y = 0.0f;
                        b->vel.x *= 0.92f; // Ground slide friction per substep
                        b->vel.z *= 0.92f;
                    }
                }
            }

            // 2. XPBD Distance Constraint Relaxation
            for (int c = 0; c < human->constraint_count; ++c) {
                ZeroRagdollConstraint *rc = &human->constraints[c];
                ZeroRagdollBone *ba = &human->bones[rc->bone_a];
                ZeroRagdollBone *bb = &human->bones[rc->bone_b];

                Vec3 delta = vec3_sub(bb->pos, ba->pos);
                float dist = vec3_length(delta);
                if (dist > 1e-5f) {
                    float diff = (dist - rc->target_dist) / dist;
                    float w_sum = ba->inv_mass + bb->inv_mass;
                    if (w_sum > 0.0f) {
                        float wa = ba->inv_mass / w_sum;
                        float wb = bb->inv_mass / w_sum;
                        Vec3 corr = vec3_scale(delta, diff * rc->stiffness);
                        ba->pos = vec3_add(ba->pos, vec3_scale(corr, wa));
                        bb->pos = vec3_sub(bb->pos, vec3_scale(corr, wb));
                    }
                }
            }
        }

        // 3. Post-Substep Velocity Update & Orientation Alignment
        Vec3 sum_pos = vec3(0.0f, 0.0f, 0.0f);
        float total_speed = 0.0f;

        for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
            ZeroRagdollBone *b = &human->bones[i];
            b->vel = vec3_scale(vec3_sub(b->pos, b->prev_pos), 1.0f / dt);
            if (b->pos.y <= b->radius + 0.025f) {
                b->vel.x *= 0.85f;
                b->vel.z *= 0.85f;
            }
            b->prev_pos = b->pos;
            sum_pos = vec3_add(sum_pos, b->pos);
            total_speed += vec3_length(b->vel);

            // Compute tumbling orientation from velocity & angular impulse
            float spd = vec3_length(b->vel);
            if (spd > 0.2f) {
                Vec3 axis = vec3_normalize(vec3(-b->vel.z, 0.2f, b->vel.x));
                Quat d_rot = quat_from_axis_angle(axis, spd * dt * 3.5f);
                b->rot = quat_mul(d_rot, b->rot);
                b->rot = quat_normalize(b->rot);
            }
        }

        human->center_pos = vec3_scale(sum_pos, 1.0f / (float)ZERO_RAGDOLL_BONE_COUNT);

        // Check if settled
        if (total_speed / (float)ZERO_RAGDOLL_BONE_COUNT < 0.35f && human->air_time > 1.0f) {
            human->settle_timer += dt;
            if (human->settle_timer > 1.0f) {
                human->state = ZERO_HUMANOID_SETTLED;
            }
        } else {
            human->settle_timer = 0.0f;
        }
    }
}

bool zero_humanoid_check_car_collision(ZeroHumanoid *human,
                                      Vec3 car_pos, Quat car_rot, Vec3 car_vel,
                                      float car_length, float car_width, float car_height,
                                      Vec3 *out_impact_pos, Vec3 *out_impact_vel) {
    if (!human) return false;

    // Fast broadphase distance check
    Vec3 diff = vec3_sub(human->center_pos, car_pos);
    float dist_sq = vec3_dot(diff, diff);
    float broad_radius = car_length + human->bounding_radius;
    if (dist_sq > broad_radius * broad_radius) {
        return false;
    }

    Quat inv_car_rot = quat_conjugate(car_rot);
    float half_w = car_width * 0.5f;
    float half_l = car_length * 0.5f;
    float car_h = car_height;
    float car_speed = vec3_length(car_vel);

    bool collided = false;
    Vec3 impact_pt = human->center_pos;

    // Narrowphase check: test each bone against 3D vehicle oriented bounding box
    for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
        ZeroRagdollBone *b = &human->bones[i];
        Vec3 rel = vec3_sub(b->pos, car_pos);
        Vec3 local_p = quat_rotate_vec3(inv_car_rot, rel);

        if (fabsf(local_p.x) < (half_w + b->radius) &&
            fabsf(local_p.z) < (half_l + b->radius) &&
            local_p.y >= -0.2f && local_p.y <= (car_h + b->radius)) {

            collided = true;
            impact_pt = b->pos;
            break;
        }
    }

    if (collided) {
        human->state = ZERO_HUMANOID_RAGDOLL;
        human->air_time = 0.0f;
        human->settle_timer = 0.0f;
        human->total_damage += fmaxf(15.0f, car_speed * 1.2f);

        // High kinetic transfer impulse: launch ragdoll forward and airborne
        Vec3 fwd = quat_rotate_vec3(car_rot, vec3(0.0f, 0.0f, 1.0f));
        float lift = 6.5f + 0.05f * car_speed;

        for (int i = 0; i < ZERO_RAGDOLL_BONE_COUNT; ++i) {
            ZeroRagdollBone *b = &human->bones[i];
            float rand_spread_x = randf_range(-3.5f, 3.5f);
            float rand_spread_z = randf_range(-2.0f, 4.0f);
            float bone_lift = lift + randf_range(-1.5f, 2.5f);

            Vec3 impulse = vec3(
                car_vel.x * 1.30f + rand_spread_x,
                fmaxf(car_vel.y, 0.0f) + bone_lift,
                car_vel.z * 1.30f + rand_spread_z
            );
            b->vel = impulse;
            b->prev_pos = vec3_sub(b->pos, vec3_scale(impulse, 0.016f));
        }

        if (out_impact_pos) *out_impact_pos = impact_pt;
        if (out_impact_vel) *out_impact_vel = vec3_add(car_vel, vec3_scale(fwd, 4.0f));
        return true;
    }

    return false;
}

// Procedural Mesh Builders
static void add_box_data(ZeroVertex *verts, uint32_t *indices,
                         uint32_t *v_count, uint32_t *i_count,
                         Vec3 min_p, Vec3 max_p, Vec2 uv_scale) {
    uint32_t base_v = *v_count;
    uint32_t base_i = *i_count;

    static const Vec3 normals[6] = {
        { 0.0f,  0.0f,  1.0f},
        { 0.0f,  0.0f, -1.0f},
        {-1.0f,  0.0f,  0.0f},
        { 1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f},
        { 0.0f, -1.0f,  0.0f}
    };

    float x0 = min_p.x, y0 = min_p.y, z0 = min_p.z;
    float x1 = max_p.x, y1 = max_p.y, z1 = max_p.z;

    float corners[6][4][3] = {
        {{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}},
        {{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}},
        {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}},
        {{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}},
        {{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}},
        {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}
    };

    for (int f = 0; f < 6; ++f) {
        uint32_t fb = base_v + (uint32_t)(f * 4);
        verts[fb + 0].pos = vec3(corners[f][0][0], corners[f][0][1], corners[f][0][2]);
        verts[fb + 1].pos = vec3(corners[f][1][0], corners[f][1][1], corners[f][1][2]);
        verts[fb + 2].pos = vec3(corners[f][2][0], corners[f][2][1], corners[f][2][2]);
        verts[fb + 3].pos = vec3(corners[f][3][0], corners[f][3][1], corners[f][3][2]);

        for (int v = 0; v < 4; ++v) {
            verts[fb + v].normal = normals[f];
        }
        verts[fb + 0].uv = vec2(0.0f, 0.0f);
        verts[fb + 1].uv = vec2(uv_scale.x, 0.0f);
        verts[fb + 2].uv = vec2(uv_scale.x, uv_scale.y);
        verts[fb + 3].uv = vec2(0.0f, uv_scale.y);

        indices[base_i + f * 6 + 0] = fb + 0;
        indices[base_i + f * 6 + 1] = fb + 1;
        indices[base_i + f * 6 + 2] = fb + 2;
        indices[base_i + f * 6 + 3] = fb + 0;
        indices[base_i + f * 6 + 4] = fb + 2;
        indices[base_i + f * 6 + 5] = fb + 3;
    }

    *v_count += 24;
    *i_count += 36;
}

ZeroMesh zero_ragdoll_create_head_mesh(void) {
    // Tesla Optimus Aerodynamic Visor Head: 16-facet rounded visor
    const int segments = 16;
    int max_verts = segments * 8 + 48;
    int max_indices = segments * 24 + 72;

    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * max_verts);
    uint32_t *indices = malloc(sizeof(uint32_t) * max_indices);
    uint32_t v_count = 0, i_count = 0;

    // Cranium Core
    add_box_data(verts, indices, &v_count, &i_count,
                 vec3(-0.11f, -0.13f, -0.12f), vec3(0.11f, 0.13f, 0.06f), vec2(1.0f, 1.0f));

    // Curved Obsidian Visor Faceplate
    float r = 0.12f;
    for (int s = 0; s < segments; ++s) {
        float a0 = -ZERO_PI * 0.40f + ((float)s / (float)segments) * ZERO_PI * 0.80f;
        float a1 = -ZERO_PI * 0.40f + ((float)(s + 1) / (float)segments) * ZERO_PI * 0.80f;

        float x0 = sinf(a0) * r, z0 = cosf(a0) * r * 0.7f + 0.02f;
        float x1 = sinf(a1) * r, z1 = cosf(a1) * r * 0.7f + 0.02f;

        uint32_t base = v_count;
        verts[base + 0].pos = vec3(x0, -0.12f, z0);
        verts[base + 1].pos = vec3(x1, -0.12f, z1);
        verts[base + 2].pos = vec3(x1,  0.12f, z1);
        verts[base + 3].pos = vec3(x0,  0.12f, z0);

        Vec3 n0 = vec3_normalize(vec3(sinf(a0), 0.0f, cosf(a0)));
        Vec3 n1 = vec3_normalize(vec3(sinf(a1), 0.0f, cosf(a1)));
        verts[base + 0].normal = n0;
        verts[base + 1].normal = n1;
        verts[base + 2].normal = n1;
        verts[base + 3].normal = n0;

        verts[base + 0].uv = vec2((float)s / (float)segments, 0.0f);
        verts[base + 1].uv = vec2((float)(s + 1) / (float)segments, 0.0f);
        verts[base + 2].uv = vec2((float)(s + 1) / (float)segments, 1.0f);
        verts[base + 3].uv = vec2((float)s / (float)segments, 1.0f);

        indices[i_count + 0] = base + 0;
        indices[i_count + 1] = base + 1;
        indices[i_count + 2] = base + 2;
        indices[i_count + 3] = base + 0;
        indices[i_count + 4] = base + 2;
        indices[i_count + 5] = base + 3;

        v_count += 4;
        i_count += 6;
    }

    ZeroMeshData data = {verts, v_count, indices, i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

ZeroMesh zero_ragdoll_create_torso_mesh(void) {
    // Contoured Chest Armor Plate & Lumbar Battery Pack
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * 128);
    uint32_t *indices = malloc(sizeof(uint32_t) * 192);
    uint32_t v_count = 0, i_count = 0;

    // Chest Front Plate
    add_box_data(verts, indices, &v_count, &i_count,
                 vec3(-0.21f, -0.26f, -0.11f), vec3(0.21f, 0.26f, 0.11f), vec2(1.0f, 1.0f));

    // Spine Spine Cover
    add_box_data(verts, indices, &v_count, &i_count,
                 vec3(-0.08f, -0.22f, -0.14f), vec3(0.08f, 0.22f, -0.10f), vec2(1.0f, 1.0f));

    ZeroMeshData data = {verts, v_count, indices, i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

ZeroMesh zero_ragdoll_create_limb_mesh(void) {
    // Cylindrical Actuator Limb
    const int sides = 8;
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * (sides * 4 + 48));
    uint32_t *indices = malloc(sizeof(uint32_t) * (sides * 6 + 72));
    uint32_t v_count = 0, i_count = 0;

    float r = 0.075f;
    float len = 0.32f;

    for (int s = 0; s < sides; ++s) {
        float a0 = ((float)s / (float)sides) * ZERO_PI * 2.0f;
        float a1 = ((float)(s + 1) / (float)sides) * ZERO_PI * 2.0f;

        float x0 = cosf(a0) * r, z0 = sinf(a0) * r;
        float x1 = cosf(a1) * r, z1 = sinf(a1) * r;

        uint32_t base = v_count;
        verts[base + 0].pos = vec3(x0, -len * 0.5f, z0);
        verts[base + 1].pos = vec3(x1, -len * 0.5f, z1);
        verts[base + 2].pos = vec3(x1,  len * 0.5f, z1);
        verts[base + 3].pos = vec3(x0,  len * 0.5f, z0);

        verts[base + 0].normal = vec3_normalize(vec3(x0, 0.0f, z0));
        verts[base + 1].normal = vec3_normalize(vec3(x1, 0.0f, z1));
        verts[base + 2].normal = vec3_normalize(vec3(x1, 0.0f, z1));
        verts[base + 3].normal = vec3_normalize(vec3(x0, 0.0f, z0));

        verts[base + 0].uv = vec2((float)s / (float)sides, 0.0f);
        verts[base + 1].uv = vec2((float)(s + 1) / (float)sides, 0.0f);
        verts[base + 2].uv = vec2((float)(s + 1) / (float)sides, 1.0f);
        verts[base + 3].uv = vec2((float)s / (float)sides, 1.0f);

        indices[i_count + 0] = base + 0;
        indices[i_count + 1] = base + 1;
        indices[i_count + 2] = base + 2;
        indices[i_count + 3] = base + 0;
        indices[i_count + 4] = base + 2;
        indices[i_count + 5] = base + 3;

        v_count += 4;
        i_count += 6;
    }

    ZeroMeshData data = {verts, v_count, indices, i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

ZeroMesh zero_ragdoll_create_decal_mesh(void) {
    // Planar horizontal quad for road surface blood stains & skid decals
    ZeroVertex verts[4] = {
        {{-1.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 1.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 1.0f, 0.0f,  1.0f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-1.0f, 0.0f,  1.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[6] = {0, 1, 2, 0, 2, 3};
    ZeroMeshData data = {verts, 4, indices, 6};
    return zero_mesh_upload(&data);
}

void zero_blood_decal_spawn(ZeroBloodDecal *decals, Vec3 pos, float radius) {
    if (!decals) return;
    for (int i = 0; i < ZERO_MAX_BLOOD_DECALS; ++i) {
        if (!decals[i].active) {
            decals[i].pos = pos;
            decals[i].radius = radius;
            decals[i].rotation = randf_range(0.0f, ZERO_PI * 2.0f);
            decals[i].alpha = 1.0f;
            decals[i].pattern = rand() % 4;
            decals[i].active = true;
            return;
        }
    }
    // Recycle oldest slot 0 if full
    decals[0].pos = pos;
    decals[0].radius = radius;
    decals[0].rotation = randf_range(0.0f, ZERO_PI * 2.0f);
    decals[0].alpha = 1.0f;
    decals[0].pattern = rand() % 4;
    decals[0].active = true;
}

void zero_blood_decal_update(ZeroBloodDecal *decals, float dt) {
    if (!decals) return;
    for (int i = 0; i < ZERO_MAX_BLOOD_DECALS; ++i) {
        if (decals[i].active) {
            decals[i].alpha -= dt * 0.035f; // Decals slowly dry & fade over 30 seconds
            if (decals[i].alpha <= 0.0f) {
                decals[i].active = false;
            }
        }
    }
}
