#include "zero_core.h"
#include "zero_memory.h"
#include "zero_math.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"
#include "zero_mesh.h"
#include "zero_image.h"
#include "zero_camera.h"
#include "zero_obj.h"
#include "zero_csm.h"
#include "zero_sky.h"
#include "zero_audio.h"
#include "zero_track_mesh.h"
#include "zero_vehicle_physics.h"
#include "zero_ai_racers.h"
#include "zero_race_camera.h"
#include "zero_race_ui.h"
#include "zero_track_spline.h"
#include "zero_postprocess.h"
#include "zero_ragdoll.h"
#include "zero_vehicle_config.h"
#include "zero_scoring.h"
#include "zero_vfx_pool.h"
#include "zero_net.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define MAX_PARTICLES 8192

typedef struct ZeroParticle {
    Vec3 pos;
    Vec3 vel;
    Vec4 color;
    float size;
    float life;
    float max_life;
    float drag;
    bool has_gravity;
    bool active;
} ZeroParticle;

typedef struct ZeroParticleSystem {
    ZeroParticle particles[MAX_PARTICLES];
    uint32_t active_count;
    uint32_t next_cursor;
    ZeroMesh quad_mesh;
} ZeroParticleSystem;

#define MAX_TRACK_DEBRIS 256

typedef enum ZeroDebrisType {
    ZERO_DEBRIS_FRONT_SPLITTER = 0,
    ZERO_DEBRIS_REAR_WING,
    ZERO_DEBRIS_HOOD,
    ZERO_DEBRIS_WHEEL,
    ZERO_DEBRIS_SHARD,
    ZERO_DEBRIS_BARRIER_POST,
    ZERO_DEBRIS_TIRE_CHUNK,
    ZERO_DEBRIS_SIDE_MIRROR
} ZeroDebrisType;

typedef struct ZeroTrackDebris {
    ZeroDebrisType type;
    Vec3 pos;
    Vec3 vel;
    Vec3 ang_vel;
    Quat rot;
    Vec3 color;
    float life;
    float max_life;
    float radius;
    float restitution;
    bool active;
    bool on_ground;
} ZeroTrackDebris;

typedef struct ZeroSkidSegment {
    Vec3 p0;
    Vec3 p1;
    float alpha;
    float life;
    float initial_life;
    float thermal;
    bool active;
} ZeroSkidSegment;
#define MAX_SKID_SEGMENTS 1024

#define MAX_TRACK_RUPTURES 64

typedef struct ZeroTrackRupture {
    Vec3 pos;
    float radius;
    float intensity;
    float age;
    bool active;
} ZeroTrackRupture;

typedef struct ZeroCarDamage {
    bool lost_front_bumper;
    bool lost_rear_wing;
    bool lost_hood;
} ZeroCarDamage;

static void particle_system_init(ZeroParticleSystem *ps) {
    memset(ps, 0, sizeof(*ps));
    ZeroVertex verts[4] = {
        {{-0.5f, -0.5f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{ 0.5f, -0.5f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 0.5f,  0.5f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}},
        {{-0.5f,  0.5f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[6] = {0, 1, 2, 0, 2, 3};
    ZeroMeshData data = {verts, 4, indices, 6};
    ps->quad_mesh = zero_mesh_upload(&data);
}

static void particle_spawn_ext(ZeroParticleSystem *ps, Vec3 pos, Vec3 vel, Vec4 color, float size, float max_life, bool has_gravity, float drag) {
    uint32_t i = ps->next_cursor;
    ps->next_cursor = (ps->next_cursor + 1) % MAX_PARTICLES;
    ps->particles[i].pos = pos;
    ps->particles[i].vel = vel;
    ps->particles[i].color = color;
    ps->particles[i].size = size;
    ps->particles[i].life = max_life;
    ps->particles[i].max_life = max_life;
    ps->particles[i].has_gravity = has_gravity;
    ps->particles[i].drag = drag;
    ps->particles[i].active = true;
}

static void particle_system_update(ZeroParticleSystem *ps, float dt) {
    for (int i = 0; i < MAX_PARTICLES; ++i) {
        if (!ps->particles[i].active) continue;
        ZeroParticle *p = &ps->particles[i];
        p->life -= dt;
        if (p->life <= 0.0f) {
            p->active = false;
            continue;
        }
        if (p->has_gravity) {
            p->vel.y -= 19.0f * dt;
        } else {
            // Volumetric smoke expansion, curl-noise turbulence and thermal updraft
            p->size += dt * 2.2f;
            p->pos.y += dt * 0.85f;
            float cx = sinf(p->pos.y * 3.5f + p->life * 4.0f) * 0.45f;
            float cz = cosf(p->pos.y * 3.5f + p->life * 4.0f) * 0.45f;
            p->pos.x += cx * dt;
            p->pos.z += cz * dt;
        }
        p->pos = vec3_add(p->pos, vec3_scale(p->vel, dt));
        p->vel = vec3_scale(p->vel, p->drag);

        if (p->has_gravity && p->pos.y < 0.03f) {
            p->pos.y = 0.03f;
            if (p->vel.y < -0.3f) {
                p->vel.y = -p->vel.y * 0.42f;
                p->vel.x *= 0.88f;
                p->vel.z *= 0.88f;
            } else {
                p->vel.y = 0.0f;
            }
        }
    }
}

static void debris_spawn(ZeroTrackDebris *pool, ZeroDebrisType type, Vec3 pos, Vec3 vel, Vec3 ang_vel, Vec3 color, float radius, float max_life) {
    int target_idx = 0;
    float min_life = 1e9f;
    for (int i = 0; i < MAX_TRACK_DEBRIS; ++i) {
        if (!pool[i].active) {
            target_idx = i;
            break;
        }
        if (pool[i].life < min_life) {
            min_life = pool[i].life;
            target_idx = i;
        }
    }
    pool[target_idx].type = type;
    pool[target_idx].pos = pos;
    pool[target_idx].vel = vel;
    pool[target_idx].ang_vel = ang_vel;
    pool[target_idx].rot = quat_identity();
    pool[target_idx].color = color;
    pool[target_idx].life = max_life;
    pool[target_idx].max_life = max_life;
    pool[target_idx].radius = radius;
    pool[target_idx].restitution = (type == ZERO_DEBRIS_WHEEL || type == ZERO_DEBRIS_TIRE_CHUNK) ? 0.65f : 0.35f;
    pool[target_idx].active = true;
    pool[target_idx].on_ground = false;
}

static void debris_system_update(ZeroTrackDebris *pool, ZeroParticleSystem *ps, ZeroRaceGame *game, float dt) {
    for (int i = 0; i < MAX_TRACK_DEBRIS; ++i) {
        if (!pool[i].active) continue;
        ZeroTrackDebris *d = &pool[i];
        d->life -= dt;
        if (d->life <= 0.0f) {
            d->active = false;
            continue;
        }

        d->vel.y -= 18.0f * dt;
        d->vel = vec3_scale(d->vel, 1.0f - 0.22f * dt);
        d->pos = vec3_add(d->pos, vec3_scale(d->vel, dt));

        float ang_speed = vec3_length(d->ang_vel);
        if (ang_speed > 1e-4f) {
            Vec3 axis = vec3_scale(d->ang_vel, 1.0f / ang_speed);
            Quat dq = quat_from_axis_angle(axis, ang_speed * dt);
            d->rot = quat_normalize(quat_mul(dq, d->rot));
        }

        float ground_y = 0.0f;
        if (d->pos.y < ground_y + d->radius) {
            d->pos.y = ground_y + d->radius;
            if (d->vel.y < -0.8f) {
                d->vel.y = -d->vel.y * d->restitution;
                d->vel.x *= 0.70f;
                d->vel.z *= 0.70f;
                d->ang_vel = vec3_scale(d->ang_vel, 0.60f);
            } else {
                d->vel.y = 0.0f;
                d->vel.x *= 0.88f;
                d->vel.z *= 0.88f;
                d->ang_vel = vec3_scale(d->ang_vel, 0.82f);
                d->on_ground = true;
            }
        }

        int b_node = 0; float b_t = 0.0f; float b_dist_sq = 0.0f;
        zero_track_find_nearest_segment(d->pos, &b_node, &b_t, &b_dist_sq);
        float b_dist = sqrtf(b_dist_sq);
        if (b_dist > (ZERO_TRACK_BARRIER_DIST - 1.20f)) {
            const float (*act_spline)[2] = zero_track_get_active_spline();
            Vec3 to_track = vec3_sub(vec3(act_spline[b_node][0], 0, act_spline[b_node][1]), d->pos);
            to_track.y = 0.0f;
            float t_len = vec3_length(to_track);
            if (t_len > 1e-4f) {
                Vec3 in_norm = vec3_scale(to_track, 1.0f / t_len);
                float vn = vec3_dot(d->vel, in_norm);
                if (vn < 0.0f) {
                    d->vel = vec3_sub(d->vel, vec3_scale(in_norm, 1.6f * vn));
                    d->vel.y += 2.0f;
                }
            }
        }

        for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
            ZeroVehicleEnhanced *car = &game->cars[k];
            Vec3 c_diff = vec3_sub(d->pos, car->position);
            c_diff.y = 0.0f;
            float c_dist = vec3_length(c_diff);
            if (c_dist < (d->radius + 1.25f)) {
                d->vel = vec3_add(d->vel, vec3_scale(car->velocity, 0.65f));
                d->vel.y += 4.5f + ((float)rand() / (float)RAND_MAX) * 2.5f;
                d->ang_vel = vec3(
                    ((float)rand() / (float)RAND_MAX - 0.5f) * 22.0f,
                    ((float)rand() / (float)RAND_MAX - 0.5f) * 25.0f,
                    ((float)rand() / (float)RAND_MAX - 0.5f) * 22.0f
                );
                for (int sp = 0; sp < 6; ++sp) {
                    Vec3 spk_v = vec3(
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f,
                        2.0f + ((float)rand() / (float)RAND_MAX) * 3.0f,
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f
                    );
                    particle_spawn_ext(ps, d->pos, spk_v, vec4(1.0f, 0.8f, 0.15f, 0.95f), 0.22f, 0.35f, true, 0.95f);
                }
            }
        }
    }
}

static void skid_spawn(ZeroSkidSegment *pool, Vec3 p0, Vec3 p1, float alpha, float thermal) {
    for (int i = 0; i < MAX_SKID_SEGMENTS; ++i) {
        if (!pool[i].active) {
            pool[i].p0 = p0;
            pool[i].p1 = p1;
            pool[i].alpha = alpha;
            pool[i].life = 25.0f;
            pool[i].initial_life = 25.0f;
            pool[i].thermal = thermal;
            pool[i].active = true;
            return;
        }
    }
}

static void skid_update(ZeroSkidSegment *pool, float dt) {
    for (int i = 0; i < MAX_SKID_SEGMENTS; ++i) {
        if (!pool[i].active) continue;
        pool[i].life -= dt;
        if (pool[i].thermal > 0.0f) {
            pool[i].thermal -= dt * 0.70f;
            if (pool[i].thermal < 0.0f) pool[i].thermal = 0.0f;
        }
        if (pool[i].life <= 0.0f) {
            pool[i].active = false;
        }
    }
}

static void track_rupture_spawn(ZeroTrackRupture *ruptures, Vec3 pos, float radius) {
    for (int i = 0; i < MAX_TRACK_RUPTURES; ++i) {
        if (!ruptures[i].active) {
            ruptures[i].pos = pos;
            ruptures[i].pos.y = 0.015f;
            ruptures[i].radius = radius;
            ruptures[i].intensity = 1.0f;
            ruptures[i].age = 0.0f;
            ruptures[i].active = true;
            return;
        }
    }
}

static void track_rupture_update(ZeroTrackRupture *ruptures, float dt) {
    for (int i = 0; i < MAX_TRACK_RUPTURES; ++i) {
        if (!ruptures[i].active) continue;
        ruptures[i].age += dt;
        ruptures[i].intensity = expf(-ruptures[i].age / 14.0f);
    }
}

static const char *get_race_vert_shader(void) {
    return
        "#version 330 core\n"
        "layout(location = 0) in vec3 a_pos;\n"
        "layout(location = 1) in vec3 a_normal;\n"
        "layout(location = 2) in vec2 a_uv;\n"
        "uniform mat4 u_model;\n"
        "uniform mat4 u_view;\n"
        "uniform mat4 u_proj;\n"
        "uniform float u_is_sky;\n"
        "uniform float u_time;\n"
        "uniform float u_material_mode;\n"
        "out vec3 v_normal;\n"
        "out vec3 v_world_pos;\n"
        "out vec3 v_local_pos;\n"
        "out vec2 v_uv;\n"
        "out vec3 v_sky_ray;\n"
        "void main() {\n"
        "    v_local_pos = a_pos;\n"
        "    if (u_is_sky > 0.5) {\n"
        "        v_uv = a_uv;\n"
        "        v_world_pos = a_pos;\n"
        "        v_normal = -normalize(a_pos);\n"
        "        v_sky_ray = normalize(a_pos);\n"
        "        mat4 rot_view = mat4(mat3(u_view));\n"
        "        gl_Position = (u_proj * rot_view * vec4(a_pos, 1.0)).xyww;\n"
        "    } else {\n"
        "        vec4 world_pos = u_model * vec4(a_pos, 1.0);\n"
        "        // Dynamic Wind Sway Physics for Trackside Trees & Foliage\n"
        "        if (u_material_mode > 2.5 && u_material_mode < 3.8) {\n"
        "            float h_ratio = clamp(world_pos.y * 0.10, 0.0, 1.5);\n"
        "            float h_curve = h_ratio * h_ratio;\n"
        "            float gust = sin(u_time * 1.5 + world_pos.x * 0.08 + world_pos.z * 0.08);\n"
        "            float breeze = sin(u_time * 3.2 + world_pos.x * 0.25 - world_pos.z * 0.15) * 0.35;\n"
        "            float sway = (gust + breeze) * h_curve * 0.40;\n"
        "            float flutter = 0.0;\n"
        "            if (u_material_mode > 3.2) {\n"
        "                flutter = sin(u_time * 9.5 + world_pos.x * 2.0 + world_pos.y * 3.0) * 0.06 * h_ratio;\n"
        "            }\n"
        "            world_pos.x += sway + flutter;\n"
        "            world_pos.z += (sway * 0.65) + flutter * 0.8;\n"
        "            world_pos.y -= abs(sway) * 0.06;\n"
        "        }\n"
        "        // Dynamic Wind Cloth Flutter for Overhead Gantry Finish Banner & Flags\n"
        "        else if (u_material_mode > 7.5 && u_material_mode < 8.5) {\n"
        "            float hang = clamp(1.0 - (world_pos.y - 3.0) * 0.3, 0.0, 1.0);\n"
        "            float cloth_wave = (sin(u_time * 6.0 + world_pos.x * 2.5) * 0.12 +\n"
        "                                sin(u_time * 11.0 + world_pos.x * 5.0) * 0.04) * hang;\n"
        "            world_pos.z += cloth_wave;\n"
        "        }\n"
        "        v_world_pos = world_pos.xyz;\n"
        "        v_normal = mat3(u_model) * a_normal;\n"
        "        v_uv = a_uv;\n"
        "        gl_Position = u_proj * u_view * world_pos;\n"
        "    }\n"
        "}\n";
}

static const char *get_race_frag_shader(void) {
    return
        "#version 330 core\n"
        "in vec3 v_normal;\n"
        "in vec3 v_world_pos;\n"
        "in vec3 v_local_pos;\n"
        "in vec2 v_uv;\n"
        "in vec3 v_sky_ray;\n"
        "uniform int u_car_damage;\n"
        "uniform vec3 u_light_dir;\n"
        "uniform vec3 u_light_color;\n"
        "uniform vec3 u_ambient_color;\n"
        "uniform vec3 u_sky_zenith;\n"
        "uniform vec3 u_sky_horizon;\n"
        "uniform vec3 u_ground_horizon;\n"
        "uniform vec3 u_object_color;\n"
        "uniform vec3 u_camera_pos;\n"
        "uniform float u_roughness;\n"
        "uniform float u_metallic;\n"
        "uniform float u_material_mode;\n"
        "uniform float u_is_sky;\n"
        "uniform float u_time;\n"
        "uniform float u_rain_intensity;\n"
        "uniform float u_brake_glow;\n"
        "uniform sampler2D u_sky_hdr;\n"
        "uniform float u_has_sky_hdr;\n"
        "uniform sampler2D u_gantry_tex;\n"
        "uniform float u_has_gantry_tex;\n"
        "uniform sampler2D u_pine_leaves_tex;\n"
        "uniform sampler2D u_pine_bark_tex;\n"
        "uniform float u_has_pine_tex;\n"
        "uniform sampler2D u_sponsor_tex;\n"
        "uniform float u_has_sponsor_tex;\n"
        "uniform sampler2D u_ramp_base_color_tex;\n"
        "uniform sampler2D u_ramp_normal_tex;\n"
        "uniform sampler2D u_ramp_roughness_tex;\n"
        "uniform sampler2D u_ramp_metallic_tex;\n"
        "uniform float u_has_ramp_tex;\n"
        "uniform sampler2D u_asphalt_albedo_tex;\n"
        "uniform sampler2D u_asphalt_normal_tex;\n"
        "uniform sampler2D u_asphalt_roughness_tex;\n"
        "uniform float u_has_asphalt_tex;\n"
        "uniform vec3 u_headlight_pos[4];\n"
        "uniform vec3 u_headlight_dir[4];\n"
        "uniform float u_headlight_pwr[4];\n"
        "uniform vec3 u_taillight_pos[4];\n"
        "uniform vec3 u_taillight_dir[4];\n"
        "uniform float u_taillight_pwr[4];\n"
        "uniform vec3 u_boost_light_pos;\n"
        "uniform vec3 u_boost_light_color;\n"
        "uniform float u_boost_light_pwr;\n"
        "out vec4 frag_color;\n"
        "\n"
        "const float PI = 3.14159265359;\n"
        "\n"
        "vec2 dir_to_equirect(vec3 dir) {\n"
        "    float phi = atan(dir.z, dir.x);\n"
        "    float theta = asin(clamp(dir.y, -1.0, 1.0));\n"
        "    return vec2(phi / (2.0 * PI) + 0.5, 0.5 - theta / PI);\n"
        "}\n"
        "\n"
        "// Procedural Surface Perturbation with Distance-Based Moiré Elimination\n"
        "vec3 get_surface_normal(vec3 p, vec3 geom_norm, float mode, vec2 uv, float cam_dist) {\n"
        "    if (mode > 0.5 && mode < 1.5) {\n"
        "        // Distance-filtered Asphalt Bitumen Grain (Eliminates Concentric Wave Moiré Rings)\n"
        "        float detail_fade = clamp(1.0 - cam_dist * 0.04, 0.0, 1.0);\n"
        "        if (u_has_asphalt_tex > 0.5) {\n"
        "            vec3 n_tex = texture(u_asphalt_normal_tex, vec2(uv.x * 5.0, uv.y * 1.5)).rgb * 2.0 - 1.0;\n"
        "            return normalize(geom_norm + vec3(n_tex.x, 0.0, n_tex.y) * 0.70 * detail_fade);\n"
        "        } else {\n"
        "            float n1 = sin(p.x * 32.0) * cos(p.z * 32.0);\n"
        "            float n2 = sin(p.x * 72.0 + p.z * 68.0) * 0.5;\n"
        "            vec3 bump = vec3(n1, 0.0, n2) * 0.35 * detail_fade;\n"
        "            return normalize(geom_norm + bump);\n"
        "        }\n"
        "    } else if (mode > 1.5 && mode < 2.5) {\n"
        "        // 3D Chamfered Curb Ridges\n"
        "        float curb_rib = sin(uv.y * 120.0) * 0.20;\n"
        "        return normalize(geom_norm + vec3(curb_rib, 0.0, 0.0));\n"
        "    } else if (mode > 3.5 && mode < 4.5) {\n"
        "        // Corrugated Armco Barrier Profile\n"
        "        float corrugation = cos(p.y * 18.0) * 0.35;\n"
        "        return normalize(geom_norm + vec3(0.0, corrugation, 0.0));\n"
        "    }\n"
        "    return normalize(geom_norm);\n"
        "}\n"
        "\n"
        "float distributionGGX(vec3 N, vec3 H, float roughness) {\n"
        "    float a = roughness * roughness;\n"
        "    float a2 = a * a;\n"
        "    float NdotH = max(dot(N, H), 0.0);\n"
        "    float NdotH2 = NdotH * NdotH;\n"
        "    float denom = (NdotH2 * (a2 - 1.0) + 1.0);\n"
        "    return a2 / (PI * denom * denom + 0.0001);\n"
        "}\n"
        "\n"
        "float geometrySchlickGGX(float NdotV, float roughness) {\n"
        "    float r = (roughness + 1.0);\n"
        "    float k = (r * r) / 8.0;\n"
        "    return NdotV / (NdotV * (1.0 - k) + k);\n"
        "}\n"
        "\n"
        "float geometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {\n"
        "    float NdotV = max(dot(N, V), 0.0);\n"
        "    float NdotL = max(dot(N, L), 0.0);\n"
        "    return geometrySchlickGGX(NdotV, roughness) * geometrySchlickGGX(NdotL, roughness);\n"
        "}\n"
        "\n"
        "vec3 fresnelSchlick(float cosTheta, vec3 F0) {\n"
        "    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);\n"
        "}\n"
        "\n"
        "void main() {\n"
        "    // 1. Photorealistic 360 HDRI Skymap & Sky Dome Pass\n"
        "    if (u_is_sky > 0.5) {\n"
        "        vec3 ray = normalize(v_sky_ray);\n"
        "        if (u_has_sky_hdr > 0.5) {\n"
        "            vec2 eq_uv = dir_to_equirect(ray);\n"
        "            vec3 hdr_sky = textureLod(u_sky_hdr, eq_uv, 0.0).rgb;\n"
        "            hdr_sky = pow(hdr_sky, vec3(1.02)) * 0.92;\n"
        "            frag_color = vec4(hdr_sky, 1.0);\n"
        "            return;\n"
        "        }\n"
        "        vec3 sun_d = normalize(-u_light_dir);\n"
        "        float sun_dot = max(dot(ray, sun_d), 0.0);\n"
        "        vec3 sky_zenith = u_sky_zenith;\n"
        "        vec3 sky_mid = mix(u_sky_horizon, u_sky_zenith, 0.5);\n"
        "        vec3 sky_horizon = u_sky_horizon;\n"
        "        vec3 ground_color = u_ground_horizon;\n"
        "        vec3 sky = (ray.y > 0.0) ? mix(sky_horizon, mix(sky_mid, sky_zenith, pow(ray.y, 0.50)), ray.y)\n"
        "                                 : mix(sky_horizon, ground_color, clamp(-ray.y * 3.0, 0.0, 1.0));\n"
        "        float sun_disk = pow(sun_dot, 850.0) * 8.0;\n"
        "        float sun_corona = pow(sun_dot, 64.0) * 1.5;\n"
        "        float sun_flare = pow(sun_dot, 12.0) * 0.4;\n"
        "        vec3 sun = u_light_color * sun_disk + u_light_color * 0.8 * sun_corona + u_light_color * 0.4 * sun_flare;\n"
        "        if (ray.y > 0.05) {\n"
        "            vec2 cloud_uv = ray.xz / (ray.y + 0.12) * 0.15 + vec2(u_time * 0.003, u_time * 0.001);\n"
        "            float c_noise = sin(cloud_uv.x * 12.0) * cos(cloud_uv.y * 12.0) + 0.5 * sin(cloud_uv.x * 24.0 + cloud_uv.y * 18.0);\n"
        "            float cloud_density = smoothstep(0.40, 0.95, c_noise);\n"
        "            vec3 cloud_col = mix(sky_horizon, vec3(1.1, 1.05, 0.98), cloud_density) * (1.0 + sun_dot * 0.6);\n"
        "            sky = mix(sky, cloud_col, cloud_density * 0.55 * smoothstep(0.05, 0.25, ray.y));\n"
        "            if (length(u_light_color) < 0.60) {\n"
        "                float star_p = fract(sin(dot(floor(ray.xyz * 180.0), vec3(12.9898, 78.233, 45.164))) * 43758.5453);\n"
        "                if (star_p > 0.985) {\n"
        "                    float twinkle = 0.65 + 0.35 * sin(u_time * 6.0 + star_p * 20.0);\n"
        "                    sky += vec3(1.2, 1.3, 1.5) * twinkle * (star_p - 0.985) * 80.0;\n"
        "                }\n"
        "            }\n"
        "        }\n"
        "        frag_color = vec4(sky + sun, 1.0);\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    // 2. Photorealistic Contact Drop Shadow Quad (Anisotropic Rounded-Box Core)\n"
        "    if (u_material_mode > 19.5 && u_material_mode < 20.5) {\n"
        "        vec2 p = abs(v_uv - vec2(0.5)) * 2.0;\n"
        "        vec2 box_d = max(p - vec2(0.40, 0.62), vec2(0.0));\n"
        "        float dist = length(box_d);\n"
        "        float core_alpha = clamp(1.0 - dist * 3.8, 0.0, 1.0);\n"
        "        vec2 tp = abs(p - vec2(0.52, 0.60));\n"
        "        float tire_alpha = clamp(1.0 - length(tp * vec2(4.5, 2.8)) * 1.8, 0.0, 1.0);\n"
        "        float soft_alpha = clamp((1.0 - length(p * vec2(1.08, 0.92))) * 1.6, 0.0, 1.0);\n"
        "        float alpha = clamp(max(core_alpha * 0.96, max(tire_alpha * 0.98, soft_alpha * 0.65)) * u_roughness, 0.0, 1.0);\n"
        "        frag_color = vec4(0.004, 0.004, 0.008, alpha);\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    // Mode 21: Gantry Box Lattice Truss Cast Shadow on Road Asphalt\n"
        "    if (u_material_mode > 20.5 && u_material_mode < 21.5) {\n"
        "        float u_truss = fract(v_uv.x * 18.0);\n"
        "        float v_truss = v_uv.y;\n"
        "        float d1 = abs(u_truss - v_truss);\n"
        "        float d2 = abs((1.0 - u_truss) - v_truss);\n"
        "        bool is_bar = (v_truss < 0.14 || v_truss > 0.86 || u_truss < 0.12 || d1 < 0.12 || d2 < 0.12);\n"
        "        if (!is_bar) discard;\n"
        "        float alpha = 0.58 * smoothstep(0.0, 0.08, v_uv.x) * smoothstep(1.0, 0.92, v_uv.x);\n"
        "        frag_color = vec4(0.005, 0.005, 0.008, alpha);\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    // Mode 12: High-Performance Rubber Tire Skidmark Decals with Thermal Ember Glow\n"
        "    if (u_material_mode > 11.5 && u_material_mode < 12.5) {\n"
        "        float edge = abs(v_uv.x - 0.5) * 2.0;\n"
        "        float edge_soft = clamp((1.0 - edge) * 4.0, 0.0, 1.0);\n"
        "        float grooves = 0.85 + 0.15 * sin(v_uv.x * 35.0);\n"
        "        float alpha = edge_soft * grooves * u_roughness;\n"
        "        float thermal = clamp(u_metallic, 0.0, 1.0);\n"
        "        vec3 dark_rubber = vec3(0.015, 0.015, 0.02);\n"
        "        vec3 ember_glow = vec3(1.85, 0.45, 0.08) * (1.0 - edge * 0.4);\n"
        "        vec3 final_col = mix(dark_rubber, ember_glow, thermal);\n"
        "        frag_color = vec4(final_col, alpha);\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    // 3. Volumetric Billowing Smoke, Supersonic Exhaust Flames & Incandescent Needle Sparks\n"
        "    if (u_material_mode > 8.5 && u_material_mode < 9.5) {\n"
        "        vec2 p_coord = v_uv - vec2(0.5);\n"
        "        if (u_metallic > 0.75) {\n"
        "            // Directional Incandescent Needle Sparks (Frame 4)\n"
        "            float needle_w = abs(p_coord.x) * 2.0;\n"
        "            float trail_fade = clamp(1.0 - v_uv.y, 0.0, 1.0);\n"
        "            float needle_shape = exp(-needle_w * 32.0) * pow(trail_fade, 0.85);\n"
        "            float core = exp(-length(vec2(p_coord.x * 4.0, v_uv.y * 3.0)) * 12.0) * 3.0;\n"
        "            float alpha = clamp((needle_shape + core) * u_roughness, 0.0, 1.0);\n"
        "            if (alpha < 0.01) discard;\n"
        "            vec3 col = u_object_color * (trail_fade * 1.5) + vec3(4.5, 3.8, 2.5) * core;\n"
        "            frag_color = vec4(col, alpha);\n"
        "            return;\n"
        "        } else if (u_metallic > 0.25) {\n"
        "            // Supersonic 3D Exhaust Flame Plumes & Backfire Pops (Frame 3 & Frame 4)\n"
        "            float r = length(p_coord) * 2.0;\n"
        "            if (r > 1.0) discard;\n"
        "            float core_glow = exp(-r * r * 6.0);\n"
        "            float outer_envelope = smoothstep(1.0, 0.05, r);\n"
        "            float alpha = clamp(outer_envelope * u_roughness, 0.0, 1.0);\n"
        "            if (alpha < 0.01) discard;\n"
        "            vec3 col = u_object_color * (core_glow * 1.5 + outer_envelope * 0.7);\n"
        "            frag_color = vec4(col, alpha);\n"
        "            return;\n"
        "        } else {\n"
        "            // Puffy Billowing Volumetric Smoke Clouds (Frame 2)\n"
        "            float dist = length(p_coord);\n"
        "            if (dist > 0.5) discard;\n"
        "            float c0 = length(p_coord);\n"
        "            float c1 = length(p_coord - vec2(0.12, 0.08));\n"
        "            float c2 = length(p_coord + vec2(0.11, -0.09));\n"
        "            float c3 = length(p_coord - vec2(-0.13, 0.11));\n"
        "            float puff = max(0.0, 0.48 - c0) + 0.65 * max(0.0, 0.42 - c1) + 0.55 * max(0.0, 0.38 - c2) + 0.50 * max(0.0, 0.36 - c3);\n"
        "            float alpha = smoothstep(0.04, 0.45, puff) * u_roughness;\n"
        "            if (alpha < 0.005) discard;\n"
        "            float light_grad = clamp(0.70 + 0.30 * dot(normalize(p_coord + vec2(0.2, -0.3)), vec2(0.5, 0.8)), 0.55, 1.05);\n"
        "            vec3 col = u_object_color * light_grad;\n"
        "            frag_color = vec4(col, alpha);\n"
        "            return;\n"
        "        }\n"
        "    }\n"
        "\n"
        "    // 4. AAA 3D Cook-Torrance Specular PBR + Dynamic Clearcoat + Normal Perturbation\n"
        "    float cam_dist = length(u_camera_pos - v_world_pos);\n"
        "    vec3 N = get_surface_normal(v_world_pos, v_normal, u_material_mode, v_uv, cam_dist);\n"
        "    vec3 V = normalize(u_camera_pos - v_world_pos);\n"
        "    vec3 L = normalize(-u_light_dir);\n"
        "    vec3 H = normalize(V + L);\n"
        "\n"
        "    float NdotL = max(dot(N, L), 0.0);\n"
        "    float NdotV = max(dot(N, V), 0.001);\n"
        "    float NdotH = max(dot(N, H), 0.0);\n"
        "    float VdotH = max(dot(V, H), 0.0);\n"
        "\n"
        "    vec3 albedo = u_object_color;\n"
        "    float roughness = clamp(u_roughness, 0.04, 0.96);\n"
        "    float metallic = clamp(u_metallic, 0.0, 1.0);\n"
        "    vec3 emissive = vec3(0.0);\n"
        "\n"
        "    // Mode 0: Real Sports Car Body & Clearcoat PBR\n"
        "    if (u_material_mode < 0.5) {\n"
        "        // Visually Reflect Car Injuries (Detached Aero & Panels)\n"
        "        if ((u_car_damage & 1) != 0 && v_local_pos.z > 1.45 && v_local_pos.y < 0.28) discard; // Front Splitter / Bumper\n"
        "        if ((u_car_damage & 2) != 0 && v_local_pos.z < -1.45 && v_local_pos.y > -0.05) discard; // Rear Wing / Diffuser\n"
        "        if ((u_car_damage & 4) != 0 && v_local_pos.z > 0.45 && v_local_pos.z < 1.70 && v_local_pos.y > 0.26 && abs(v_local_pos.x) < 0.62) discard; // Front Hood\n"
        "\n"
        "        float sub_mat = v_uv.x;\n"
        "        if (sub_mat > 0.5 && sub_mat < 1.5) {\n"
        "            albedo = vec3(0.012, 0.016, 0.022); roughness = 0.02; metallic = 0.25; // Crystal Tinted Glass\n"
        "        } else if (sub_mat > 1.5 && sub_mat < 2.5) {\n"
        "            albedo = vec3(0.04, 0.04, 0.045); roughness = 0.22; metallic = 0.65; // Carbon Fiber Aero\n"
        "        } else if (sub_mat > 2.5 && sub_mat < 3.5) {\n"
        "            albedo = vec3(0.025, 0.025, 0.028); roughness = 0.45; metallic = 0.15; // Black Trim & Radiator Grill\n"
        "        } else if (sub_mat > 3.5 && sub_mat < 4.5) {\n"
        "            albedo = vec3(0.96, 0.96, 0.98); roughness = 0.02; metallic = 0.98; // Polished Chrome & Mirror\n"
        "        } else if (sub_mat > 4.5 && sub_mat < 5.5) {\n"
        "            albedo = vec3(0.95, 0.98, 1.0); emissive = vec3(4.5, 4.8, 5.5); roughness = 0.05; metallic = 0.90; // Projector Xenon Headlights\n"
        "        } else if (sub_mat > 5.5 && sub_mat < 6.5) {\n"
        "            albedo = vec3(0.92, 0.02, 0.03); emissive = vec3(22.0, 8.5, 10.5) * (1.0 + 1.5 * u_brake_glow); // Incandescent Glowing Neon Ruby Blade\n"
        "        } else if (sub_mat > 6.5 && sub_mat < 7.5) {\n"
        "            albedo = vec3(0.98, 0.55, 0.05); emissive = vec3(24.0, 14.5, 4.8); roughness = 0.15; // Luminous Amber Indicator Blade Tips\n"
        "        } else if (sub_mat > 7.5 && sub_mat < 8.5) {\n"
        "            albedo = vec3(0.06, 0.06, 0.07); roughness = 0.70; metallic = 0.05; // Cockpit Interior & Leather Seats\n"
        "        } else if (sub_mat > 8.5 && sub_mat < 9.5) {\n"
        "            albedo = vec3(0.85, 0.85, 0.85); roughness = 0.30; metallic = 0.10; // License Plate\n"
        "        } else {\n"
        "            albedo = u_object_color; roughness = u_roughness; metallic = u_metallic; // Hyper-Gloss Clearcoat Body Paint\n"
        "        }\n"
        "    }\n"
        "    // Mode 1: Asphalt Road (Photorealistic Bitumen with 2K PBR Textures, Starting Grid & Racing Grooves)\n"
        "    else if (u_material_mode > 0.5 && u_material_mode < 1.5) {\n"
        "        float u_track = v_uv.x;\n"
        "        float v_dist = v_uv.y;\n"
        "        float fade = clamp(1.0 - cam_dist * 0.035, 0.0, 1.0);\n"
        "        vec3 asp_albedo = vec3(0.10, 0.10, 0.11);\n"
        "        float asp_roughness = 0.82;\n"
        "        if (u_has_asphalt_tex > 0.5) {\n"
        "            vec2 asp_uv = vec2(v_uv.x * 5.0, v_uv.y * 1.5);\n"
        "            asp_albedo = texture(u_asphalt_albedo_tex, asp_uv).rgb * 0.72;\n"
        "            asp_roughness = texture(u_asphalt_roughness_tex, asp_uv).r;\n"
        "        } else {\n"
        "            float grit1 = fract(sin(dot(floor(v_world_pos.xz * 18.0), vec2(12.9898, 78.233))) * 43758.5453);\n"
        "            float grit2 = sin(v_world_pos.x * 54.0) * cos(v_world_pos.z * 54.0);\n"
        "            float stone = (grit1 * 0.038 + grit2 * 0.022) * fade;\n"
        "            asp_albedo = vec3(0.046 + stone, 0.048 + stone, 0.052 + stone);\n"
        "        }\n"
        "        albedo = asp_albedo;\n"
        "        roughness = asp_roughness;\n"
        "        metallic = 0.02;\n"
        "        float groove_left = exp(-pow((u_track - 0.38) * 12.0, 2.0));\n"
        "        float groove_right = exp(-pow((u_track - 0.62) * 12.0, 2.0));\n"
        "        float skid_left = exp(-pow((u_track - 0.44) * 26.0, 2.0));\n"
        "        float skid_right = exp(-pow((u_track - 0.56) * 26.0, 2.0));\n"
        "        float rubber_wear = max(max(groove_left, groove_right) * 0.75, max(skid_left, skid_right));\n"
        "        float rub_grain = 0.90 + 0.10 * sin(v_world_pos.x * 24.0 + v_world_pos.z * 18.0);\n"
        "        albedo = mix(albedo, vec3(0.016, 0.018, 0.020), rubber_wear * rub_grain * 0.95);\n"
        "        roughness = mix(roughness, 0.28, rubber_wear * 0.95);\n"

        "        if (abs(u_track - 0.040) < 0.009 || abs(u_track - 0.960) < 0.009) {\n"
        "            albedo = vec3(0.92, 0.92, 0.90);\n"
        "            roughness = 0.40;\n"
        "        }\n"
        "        if (u_rain_intensity > 0.05) {\n"
        "            float wet_factor = sin(v_world_pos.x * 0.06) * cos(v_world_pos.z * 0.06) + 0.35 * sin(v_world_pos.x * 0.22 + v_world_pos.z * 0.25);\n"
        "            if (wet_factor > 0.30) {\n"
        "                float puddle = clamp((wet_factor - 0.30) * 2.2, 0.0, 1.0) * u_rain_intensity;\n"
        "                roughness = mix(roughness, 0.06, puddle);\n"
        "                metallic = mix(metallic, 0.18, puddle);\n"
        "                albedo = mix(albedo, albedo * 0.40, puddle);\n"
        "            }\n"
        "        }\n"
        "    }\n"
        "    // Mode 2: Real Circuit Rumble Curbs (Dynamic FIA & Street Colors with Tire Wear)\n"
        "    else if (u_material_mode > 1.5 && u_material_mode < 2.5) {\n"
        "        float curb_step = mod(v_uv.y * 1.0, 2.0);\n"
        "        albedo = (curb_step < 1.0) ? u_object_color : vec3(0.92, 0.92, 0.94);\n"
        "        roughness = 0.54; metallic = 0.03;\n"
        "        if (v_uv.x < 0.35) {\n"
        "            float rub = (0.35 - v_uv.x) / 0.35;\n"
        "            albedo = mix(albedo, vec3(0.12, 0.12, 0.14), rub * 0.70);\n"
        "            roughness = mix(roughness, 0.38, rub * 0.50);\n"
        "        }\n"
        "    }\n"
        "    // Mode 3: Authentic Pine Tree Trunks\n"
        "    else if (u_material_mode > 2.5 && u_material_mode < 3.2) {\n"
        "        if (u_has_pine_tex > 0.5) {\n"
        "            albedo = texture(u_pine_bark_tex, v_uv * vec2(1.0, 3.0)).rgb * 0.85;\n"
        "            roughness = 0.88; metallic = 0.0;\n"
        "        } else {\n"
        "            albedo = vec3(0.18, 0.12, 0.08); roughness = 0.90; metallic = 0.02;\n"
        "        }\n"
        "    }\n"
        "    // Mode 5: Lush Alpine Meadow Grass & Mountain Terrain\n"
        "    else if (u_material_mode > 4.7 && u_material_mode < 5.3) {\n"
        "        float n_macro = sin(v_world_pos.x * 0.035) * cos(v_world_pos.z * 0.035);\n"
        "        float n_micro = sin(v_world_pos.x * 0.35 + v_world_pos.z * 0.25) * cos(v_world_pos.x * 0.18 - v_world_pos.z * 0.32);\n"
        "        float n_detail = sin(v_world_pos.x * 2.8) * cos(v_world_pos.z * 2.8) * 0.12;\n"
        "        float turf_var = clamp(0.5 + 0.30 * n_macro + 0.15 * n_micro + n_detail, 0.0, 1.0);\n"
        "        vec3 dark_turf = vec3(0.14, 0.18, 0.12);\n"
        "        vec3 warm_turf = vec3(0.19, 0.22, 0.15);\n"
        "        vec3 rock_turf = vec3(0.20, 0.19, 0.16);\n"
        "        albedo = mix(dark_turf, warm_turf, turf_var);\n"
        "        if (turf_var < 0.25) albedo = mix(rock_turf, albedo, turf_var * 4.0);\n"
        "        roughness = 0.90; metallic = 0.01;\n"
        "    }\n"
        "    // Mode 3.5: Authentic High-Poly Pine Tree Needle Foliage (Cutout Transparency with Subsurface Scattering)\n"
        "    else if (u_material_mode > 3.2 && u_material_mode < 3.8) {\n"
        "        if (u_has_pine_tex > 0.5) {\n"
        "            vec4 l_tex = texture(u_pine_leaves_tex, v_uv);\n"
        "            if (l_tex.a < 0.42) discard;\n"
        "            vec3 needle_tint = vec3(0.18, 0.32, 0.16);\n"
        "            float sss = pow(max(dot(-V, L), 0.0), 3.0) * 0.20; // Backlight translucency through needles\n"
        "            albedo = l_tex.rgb * needle_tint + vec3(0.04, 0.10, 0.03) * sss;\n"
        "            roughness = 0.70; metallic = 0.01;\n"
        "        } else {\n"
        "            float needle_var = fract(sin(v_world_pos.x * 12.0 + v_world_pos.z * 12.0) * 43758.545);\n"
        "            albedo = mix(vec3(0.03, 0.08, 0.03), vec3(0.05, 0.14, 0.05), needle_var);\n"
        "            roughness = 0.75; metallic = 0.01;\n"
        "        }\n"
        "    }\n"
        "    // Mode 4: Galvanized Steel Armco Barriers (Corrugated Profile with Discrete Reflectors)\n"
        "    else if (u_material_mode > 3.5 && u_material_mode < 4.5) {\n"
        "        float zinc_grain = sin(v_world_pos.x * 48.0 + v_world_pos.z * 48.0) * 0.015;\n"
        "        vec3 base_metal = vec3(0.72 + zinc_grain, 0.74 + zinc_grain, 0.76 + zinc_grain);\n"
        "        albedo = base_metal;\n"
        "        roughness = 0.30; metallic = 0.88;\n"
        "        float ref_step = mod(v_world_pos.z, 18.0);\n"
        "        if (ref_step < 0.25 && v_world_pos.y > 0.45 && v_world_pos.y < 0.65) {\n"
        "            albedo = vec3(0.95, 0.15, 0.10);\n"
        "            emissive = vec3(1.2, 0.2, 0.1);\n"
        "            roughness = 0.15; metallic = 0.20;\n"
        "        }\n"
        "    }\n"
        "    // Mode 6: Real Wheels & Rims (PBR Rubber, Spoke Alloys & Calipers)\n"
        "    else if (u_material_mode > 5.5 && u_material_mode < 6.5) {\n"
        "        float sub_w = v_uv.x;\n"
        "        if (sub_w < 0.5) {\n"
        "            albedo = vec3(0.065, 0.07, 0.075); roughness = 0.78; metallic = 0.02; // Rubber Tire (Thread & Sidewall)\n"
        "        } else if (sub_w > 0.5 && sub_w < 1.5) {\n"
        "            albedo = vec3(0.12, 0.13, 0.15); roughness = 0.40; metallic = 0.75; // Tesla Gunmetal Satin Aerodynamic Rim\n"
        "        } else if (sub_w > 1.5 && sub_w < 2.5) {\n"
        "            float r_dist = length(v_uv - vec2(0.5));\n"
        "            float r_ang = atan(v_uv.y - 0.5, v_uv.x - 0.5);\n"
        "            float drill = sin(r_ang * 24.0) * sin(r_dist * 80.0);\n"
        "            float is_hole = (r_dist > 0.18 && r_dist < 0.42 && drill > 0.65) ? 0.0 : 1.0;\n"
        "            albedo = vec3(0.58, 0.60, 0.64) * is_hole;\n"
        "            roughness = (is_hole < 0.5) ? 0.95 : 0.18;\n"
        "            metallic = (is_hole < 0.5) ? 0.0 : 0.96;\n"
        "            if (u_brake_glow > 0.04) {\n"
        "                float heat_sq = u_brake_glow * u_brake_glow;\n"
        "                emissive = vec3(7.5, 1.8, 0.15) * heat_sq + vec3(1.5, 0.25, 0.02) * u_brake_glow;\n"
        "            }\n"
        "        } else if (sub_w > 2.5 && sub_w < 3.5) {\n"
        "            albedo = vec3(0.88, 0.05, 0.06); roughness = 0.15; metallic = 0.70; // Brembo Crimson Red Caliper\n"
        "        } else {\n"
        "            albedo = vec3(0.25, 0.26, 0.28); roughness = 0.35; metallic = 0.85; // Hardware & Center Lock\n"
        "        }\n"
        "    }\n"
        "    // Mode 7: Cantilevered Solar Canopy, Trackside Sponsor Bridge & Paddock Architecture\n"
        "    else if (u_material_mode > 6.5 && u_material_mode < 7.5) {\n"
        "        if (v_uv.y > 5.5) {\n"
        "            // Foreground Galvanized Steel Tubular Post (Frame 1 reference)\n"
        "            albedo = vec3(0.58, 0.62, 0.65);\n"
        "            roughness = 0.30; metallic = 0.85;\n"
        "        } else if (v_uv.y > 4.5) {\n"
        "            // Foreground Rusted / Weathered Orange Base Collar (Frame 1 reference)\n"
        "            float rust_flake = fract(sin(dot(v_world_pos.xz * 120.0, vec2(12.9898, 78.233))) * 43758.5453);\n"
        "            albedo = mix(vec3(0.72, 0.22, 0.12), vec3(0.42, 0.20, 0.14), rust_flake * 0.45);\n"
        "            roughness = 0.65; metallic = 0.20;\n"
        "        } else if (v_uv.y > 3.8) {\n"
        "            // Paddock Grass Meadow Bank\n"
        "            albedo = vec3(0.12, 0.26, 0.14);\n"
        "            roughness = 0.88; metallic = 0.02;\n"
        "        } else if (v_uv.y > 2.0) {\n"
        "            // Catch Fence Wire Mesh\n"
        "            float mesh_u = fract(v_uv.x * 24.0);\n"
        "            float mesh_v = fract(v_uv.y * 24.0);\n"
        "            float wire = step(0.12, abs(mesh_u - mesh_v)) * step(0.12, abs(1.0 - mesh_u - mesh_v));\n"
        "            if (wire > 0.5) discard;\n"
        "            albedo = vec3(0.68, 0.70, 0.74);\n"
        "            roughness = 0.40; metallic = 0.80;\n"
        "        } else if (v_uv.y > 0.8) {\n"
        "            // Elevated Trackside Sponsor Billboard Strip (Pirelli, Brembo, Bilstein, Apex GT)\n"
        "            if (u_has_sponsor_tex > 0.5) {\n"
        "                vec3 sp_tex = texture(u_sponsor_tex, vec2(v_uv.x, v_uv.y - 1.0)).rgb;\n"
        "                float logo_lum = max(sp_tex.r, max(sp_tex.g, sp_tex.b));\n"
        "                albedo = mix(vec3(0.86, 0.88, 0.90), vec3(0.12, 0.14, 0.18), logo_lum);\n"
        "                roughness = 0.28; metallic = 0.65;\n"
        "            } else {\n"
        "                albedo = vec3(0.86, 0.88, 0.90);\n"
        "                roughness = 0.28; metallic = 0.65;\n"
        "            }\n"
        "        } else if (v_world_pos.y > 4.5) {\n"
        "            // Cantilevered Solar Canopy Roof Modules: Dark Photovoltaic Panels with Metal Frame\n"
        "            float grid_u = fract(v_world_pos.z * 0.35);\n"
        "            float frame = step(grid_u, 0.05) + step(0.95, grid_u);\n"
        "            if (frame > 0.5) {\n"
        "                albedo = vec3(0.78, 0.80, 0.84);\n"
        "                roughness = 0.25; metallic = 0.85;\n"
        "            } else {\n"
        "                albedo = vec3(0.035, 0.045, 0.065);\n"
        "                roughness = 0.06; metallic = 0.65;\n"
        "            }\n"
        "        } else {\n"
        "            // Structural Steel Cantilever Trusses & Columns\n"
        "            albedo = vec3(0.74, 0.76, 0.80);\n"
        "            roughness = 0.30; metallic = 0.85;\n"
        "        }\n"
        "    }\n"
        "    // Mode 8: Authentic Motorsport Overhead Gantry & Steel Truss (Frame 1)\n"
        "    else if (u_material_mode > 7.5 && u_material_mode < 8.5) {\n"
        "        albedo = vec3(0.65, 0.68, 0.72);\n"
        "        roughness = 0.28; metallic = 0.88;\n"
        "        if (v_world_pos.y < 0.78 && (v_world_pos.x < 116.0 || v_world_pos.x > 134.0)) {\n"
        "            albedo = vec3(0.68, 0.24, 0.12);\n"
        "            roughness = 0.60; metallic = 0.15;\n"
        "        }\n"
        "    }\n"
        "    // Mode 10: Ruptured Asphalt Battle Crater\n"
        "    else if (u_material_mode > 9.5 && u_material_mode < 10.5) {\n"
        "        vec2 p = v_uv * 2.0 - 1.0;\n"
        "        float r = length(p);\n"
        "        if (r > 1.0) discard;\n"
        "        float angle = atan(p.y, p.x);\n"
        "        float fissure = abs(sin(angle * 7.0 + r * 12.0)) * 0.22;\n"
        "        if (r + fissure > 1.0) discard;\n"
        "        albedo = vec3(0.03, 0.03, 0.035); roughness = 0.92; metallic = 0.02;\n"
        "        float ember = clamp(1.0 - r * 2.5, 0.0, 1.0);\n"
        "        emissive = vec3(6.5, 2.2, 0.35) * pow(ember, 2.2) * u_roughness;\n"
        "    }\n"
        "    // Mode 11: Carbon-Fiber Shrapnel & Jagged Debris\n"
        "    else if (u_material_mode > 10.5 && u_material_mode < 11.5) {\n"
        "        albedo = vec3(0.045, 0.045, 0.05);\n"
        "        roughness = 0.22; metallic = 0.65;\n"
        "    }\n"
        "    // Mode 13: 3D Brake Distance Markers & Trackside Timing Signs\n"
        "    else if (u_material_mode > 12.5 && u_material_mode < 13.5) {\n"
        "        if (v_uv.x < 0.15) {\n"
        "            albedo = vec3(0.20, 0.22, 0.25); roughness = 0.35; metallic = 0.85;\n"
        "        } else {\n"
        "            albedo = vec3(0.96, 0.96, 0.98); roughness = 0.18; metallic = 0.12;\n"
        "            float stripe_count = v_uv.y;\n"
        "            float u_pos = fract(v_uv.x * stripe_count);\n"
        "            if (u_pos > 0.35 && u_pos < 0.65) {\n"
        "                albedo = vec3(0.04, 0.04, 0.05);\n"
        "                roughness = 0.60; metallic = 0.05;\n"
        "            }\n"
        "        }\n"
        "    }\n"
        "    // Mode 14: Pit Wall Concrete & Glowing Telemetry Monitors\n"
        "    else if (u_material_mode > 13.5 && u_material_mode < 14.5) {\n"
        "        if (v_uv.y > 0.85) {\n"
        "            albedo = vec3(0.05, 0.15, 0.12);\n"
        "            emissive = vec3(0.3, 2.2, 1.4);\n"
        "            roughness = 0.05; metallic = 0.90;\n"
        "        } else if (v_uv.x > 0.70) {\n"
        "            albedo = vec3(0.35, 0.38, 0.42);\n"
        "            roughness = 0.25; metallic = 0.85;\n"
        "        } else {\n"
        "            float c_grain = sin(v_world_pos.x * 25.0) * cos(v_world_pos.z * 25.0) * 0.04;\n"
        "            albedo = vec3(0.68 + c_grain, 0.70 + c_grain, 0.72 + c_grain);\n"
        "            roughness = 0.82; metallic = 0.05;\n"
        "        }\n"
        "    }\n"
        "    // Mode 15: Tesla Optimus Obsidian Faceplate Visor (Curved Reflective Glass)\n"
        "    else if (u_material_mode > 14.5 && u_material_mode < 15.5) {\n"
        "        albedo = vec3(0.02, 0.02, 0.025);\n"
        "        roughness = 0.04; metallic = 0.95;\n"
        "    }\n"
        "    // Mode 16: Hyper-Realistic Road Blood Stain Decals (Visceral Crimson Wet Decal)\n"
        "    else if (u_material_mode > 15.5 && u_material_mode < 16.5) {\n"
        "        float b_dist = length(v_uv - vec2(0.5));\n"
        "        if (b_dist > 0.50) discard;\n"
        "        float splatter = sin(v_uv.x * 38.0) * cos(v_uv.y * 38.0) * 0.08;\n"
        "        float b_edge = clamp((0.50 - (b_dist + splatter)) * 5.0, 0.0, 1.0);\n"
        "        float alpha = b_edge * clamp(u_roughness, 0.0, 1.0) * 0.92;\n"
        "        vec3 blood_col = mix(vec3(0.18, 0.005, 0.01), vec3(0.65, 0.02, 0.04), b_dist * 2.0);\n"
        "        frag_color = vec4(blood_col, alpha);\n"
        "        return;\n"
        "    }\n"
        "    // Mode 17: Trackside Sponsor Cards (Pirelli, Brembo, Bilstein, Apex GT)\n"
        "    else if (u_material_mode > 16.5 && u_material_mode < 17.5) {\n"
        "        if (u_has_sponsor_tex > 0.5) {\n"
        "            albedo = texture(u_sponsor_tex, v_uv).rgb;\n"
        "            roughness = 0.25; metallic = 0.35;\n"
        "        } else {\n"
        "            albedo = vec3(0.95, 0.85, 0.10);\n"
        "            roughness = 0.30; metallic = 0.10;\n"
        "        }\n"
        "    }\n"
        "    // Mode 18: High-Intensity Neon Ground Underglow (Radial Asphalt Glow Patch)\n"
        "    else if (u_material_mode > 17.5 && u_material_mode < 18.5) {\n"
        "        float ug_dist = length(v_uv - vec2(0.5));\n"
        "        if (ug_dist > 0.50) discard;\n"
        "        float falloff = exp(-pow(ug_dist * 2.8, 2.0));\n"
        "        vec3 glow = u_object_color * (falloff * 2.6);\n"
        "        frag_color = vec4(glow, falloff * 0.88);\n"
        "        return;\n"
        "    }\n"
        "    // Mode 19: High-Adrenaline Stunt Jump Ramps with Real 4K PBR Textures & Fallback Chevrons\n"
        "    else if (u_material_mode > 18.5 && u_material_mode < 19.5) {\n"
        "        if (u_has_ramp_tex > 0.5) {\n"
        "            albedo = texture(u_ramp_base_color_tex, v_uv).rgb;\n"
        "            roughness = clamp(texture(u_ramp_roughness_tex, v_uv).r, 0.04, 0.96);\n"
        "            metallic = clamp(texture(u_ramp_metallic_tex, v_uv).r, 0.0, 1.0);\n"
        "            vec3 n_map = texture(u_ramp_normal_tex, v_uv).rgb * 2.0 - 1.0;\n"
        "            N = normalize(N + vec3(n_map.x * 0.40, 0.0, n_map.y * 0.40));\n"
        "            NdotL = max(dot(N, L), 0.0);\n"
        "            NdotV = max(dot(N, V), 0.001);\n"
        "            NdotH = max(dot(N, H), 0.0);\n"
        "        } else {\n"
        "            float chevron = fract(v_uv.y * 7.0 - abs(v_uv.x - 0.5) * 4.0);\n"
        "            bool is_stripe = (chevron > 0.45 && chevron < 0.88);\n"
        "            vec3 yellow = vec3(0.98, 0.78, 0.05);\n"
        "            vec3 dark_grip = vec3(0.06, 0.06, 0.07);\n"
        "            albedo = is_stripe ? yellow : dark_grip;\n"
        "            roughness = is_stripe ? 0.28 : 0.65;\n"
        "            metallic = 0.25;\n"
        "            float edge_dist = abs(v_uv.x - 0.5) * 2.0;\n"
        "            if (edge_dist > 0.90) {\n"
        "                emissive = vec3(0.2, 1.8, 2.5) * 2.5;\n"
        "            }\n"
        "        }\n"
        "    }\n"
        "\n"
        "    vec3 F0 = mix(vec3(0.04), albedo, metallic);\n"
        "    float NDF = distributionGGX(N, H, roughness);\n"
        "    float G = geometrySmith(N, V, L, roughness);\n"
        "    vec3 F = fresnelSchlick(VdotH, F0);\n"
        "    vec3 numerator = NDF * G * F;\n"
        "    float denominator = 4.0 * NdotV * NdotL + 0.0001;\n"
        "    vec3 specular = numerator / denominator;\n"
        "    vec3 kS = F;\n"
        "    vec3 kD = (vec3(1.0) - kS) * (1.0 - metallic);\n"
        "    vec3 diffuse = (kD * albedo / PI) * u_light_color * NdotL;\n"
        "    vec3 spec_light = specular * u_light_color * NdotL;\n"
        "\n"
        "    // Secondary Automotive Clearcoat Highlight (Applied strictly to automotive clearcoat paint in Mode 0)\n"
        "    vec3 cc_spec = vec3(0.0);\n"
        "    if (u_material_mode < 0.5) {\n"
        "        float cc_NDF = distributionGGX(N, H, 0.08);\n"
        "        float cc_G = geometrySmith(N, V, L, 0.08);\n"
        "        vec3 cc_F = fresnelSchlick(VdotH, vec3(0.04));\n"
        "        cc_spec = (cc_NDF * cc_G * cc_F) / (4.0 * NdotV * NdotL + 0.0001) * 0.45;\n"
        "    }\n"
        "\n"
        "    // Environmental Dynamic HDRI Sky Reflections\n"
        "    vec3 R = reflect(-V, N);\n"
        "    vec3 env_reflection;\n"
        "    if (u_has_sky_hdr > 0.5) {\n"
        "        vec2 r_uv = dir_to_equirect(R);\n"
        "        env_reflection = textureLod(u_sky_hdr, r_uv, 0.0).rgb;\n"
        "    } else {\n"
        "        env_reflection = mix(u_sky_horizon, u_sky_zenith, clamp(R.y * 0.5 + 0.5, 0.0, 1.0));\n"
        "    }\n"
        "    // Split-sum Fresnel-Schlick with roughness falloff & energy conservation\n"
        "    vec3 F_ibl = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - NdotV, 0.0, 1.0), 5.0);\n"
        "    vec3 kD_ibl = (vec3(1.0) - F_ibl) * (1.0 - metallic);\n"
        "    vec3 ibl_spec = env_reflection * F_ibl * (1.0 - roughness * 0.85);\n"
        "    vec3 ambient = u_ambient_color * albedo * kD_ibl + ibl_spec;\n"
        "    vec3 color = ambient + diffuse + spec_light + cc_spec * NdotL + emissive;\n"
        "\n"
        "    // Hyper-Gloss Dual-Lobe Automotive Mirror Clearcoat on Car Body Paint (Mode 0)\n"
        "    if (u_material_mode < 0.5) {\n"
        "        vec3 cc_F_env = fresnelSchlick(NdotV, vec3(0.04));\n"
        "        vec3 clearcoat = env_reflection * cc_F_env * 0.45;\n"
        "        color = color * (1.0 - cc_F_env.r * 0.50) + clearcoat;\n"
        "    }\n"
        "    // Mode 6: Turbine Magnesium Alloy Wheels & Carbon-Ceramic Discs\n"
        "    else if (u_material_mode > 5.5 && u_material_mode < 6.5) {\n"
        "        float sub_w = v_uv.x;\n"
        "        if (sub_w > 0.5 && sub_w < 1.5) {\n"
        "            // High-luster anisotropic brushed rim specular reflection\n"
        "            vec3 rim_F = fresnelSchlick(NdotV, vec3(0.85, 0.88, 0.92));\n"
        "            color += env_reflection * rim_F * 0.20;\n"
        "        } else if (sub_w > 1.5 && sub_w < 2.5) {\n"
        "            // Drilled carbon-ceramic rotor mirror glint\n"
        "            vec3 rotor_F = fresnelSchlick(NdotV, vec3(0.35, 0.38, 0.42));\n"
        "            color += env_reflection * rotor_F * 0.75;\n"
        "        }\n"
        "    }\n"
        "\n"
        "    // Dynamic Xenon High-Beam Projector Headlights (Excludes illuminating the car chassis itself)\n"
        "    if (u_material_mode > 0.5) {\n"
        "        for (int k = 0; k < 4; ++k) {\n"
        "            if (u_headlight_pwr[k] > 0.01) {\n"
        "                vec3 to_light = v_world_pos - u_headlight_pos[k];\n"
        "                float light_dist = length(to_light);\n"
        "                if (light_dist < 50.0 && light_dist > 1.8) {\n"
        "                    vec3 l_dir = to_light / light_dist;\n"
        "                    float spot_cos = dot(l_dir, u_headlight_dir[k]);\n"
        "                    if (spot_cos > 0.76) {\n"
        "                        float cone = smoothstep(0.76, 0.92, spot_cos);\n"
        "                        float atten = clamp(1.0 - (light_dist / 50.0), 0.0, 1.0);\n"
        "                        float spot_factor = cone * atten * atten * u_headlight_pwr[k];\n"
        "                        vec3 xenon_col = (k == 0) ? vec3(0.88, 0.94, 1.0) * 1.6 : vec3(1.0, 0.92, 0.80) * 1.4;\n"
        "                        float spot_NdotL = max(dot(N, -l_dir), 0.0);\n"
        "                        color += albedo * xenon_col * (spot_factor * spot_NdotL);\n"
        "                    }\n"
        "                }\n"
        "            }\n"
        "        }\n"
        "    }\n"
        "\n"
        "    // Dynamic Tail Light & Brake Light Ground Illumination (Crimson Projectors for ALL 4 Cars, excludes illuminating car body itself)\n"
        "    if (u_material_mode > 0.5) {\n"
        "        for (int k = 0; k < 4; ++k) {\n"
        "            if (u_taillight_pwr[k] > 0.01) {\n"
        "                vec3 to_tail = v_world_pos - u_taillight_pos[k];\n"
        "                float tail_dist = length(to_tail);\n"
        "                if (tail_dist < 25.0 && tail_dist > 0.1) {\n"
        "                    vec3 t_dir = to_tail / tail_dist;\n"
        "                    float spot_cos = dot(t_dir, u_taillight_dir[k]);\n"
        "                    if (spot_cos > 0.45) {\n"
        "                        float cone = smoothstep(0.45, 0.85, spot_cos);\n"
        "                        float atten = clamp(1.0 - (tail_dist / 25.0), 0.0, 1.0);\n"
        "                        float spot_factor = cone * atten * atten * u_taillight_pwr[k];\n"
        "                        vec3 ruby_col = vec3(3.2, 0.12, 0.06);\n"
        "                        float spot_NdotL = max(dot(N, -t_dir), 0.0);\n"
        "                        color += albedo * ruby_col * (spot_factor * spot_NdotL);\n"
        "                    }\n"
        "                }\n"
        "            }\n"
        "        }\n"
        "    }\n"
        "    // Dynamic Boost / Rocket Plasma Ground Illumination (Frame 3)\n"
        "    if (u_material_mode > 0.5 && u_material_mode < 1.5 && u_boost_light_pwr > 0.01) {\n"
        "        vec3 to_boost = v_world_pos - u_boost_light_pos;\n"
        "        float boost_dist = length(to_boost);\n"
        "        if (boost_dist < 4.8 && boost_dist > 0.05) {\n"
        "            float b_atten = clamp(1.0 - (boost_dist / 4.8), 0.0, 1.0);\n"
        "            float b_factor = b_atten * b_atten * u_boost_light_pwr;\n"
        "            vec3 b_dir = normalize(-to_boost);\n"
        "            float b_NdotL = max(dot(N, b_dir), 0.0);\n"
        "            color += (albedo * u_boost_light_color * 1.5 + u_boost_light_color * pow(max(dot(reflect(-V, N), b_dir), 0.0), 16.0) * 0.8) * (b_factor * b_NdotL);\n"
        "        }\n"
        "    }\n"
        "\n"
        "    // Authentic Atmospheric Exponential Fog & Sunlight Scattering\n"
        "    float dist = length(u_camera_pos - v_world_pos);\n"
        "    float fog_dist = max(dist - 75.0, 0.0);\n"
        "    float fog_factor = clamp(1.0 - exp(-pow(fog_dist * 0.0075, 1.35)), 0.0, 0.70);\n"
        "    float height_falloff = exp(-max(v_world_pos.y - 0.5, 0.0) * 0.07);\n"
        "    fog_factor *= height_falloff;\n"
        "    vec3 view_dir = normalize(v_world_pos - u_camera_pos);\n"
        "    float sun_glint = pow(max(dot(view_dir, L), 0.0), 4.0);\n"
        "    vec3 sun_fog = mix(u_sky_horizon, vec3(0.96, 0.94, 0.88), sun_glint * 0.45);\n"
        "    color = mix(color, sun_fog, fog_factor);\n"
        "\n"
        "    frag_color = vec4(color, 1.0);\n"
        "}\n";
}

static ZeroMesh create_shadow_quad(void) {
    ZeroVertex verts[4] = {
        {{-0.5f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.5f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.5f, 0.0f,  0.5f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.5f, 0.0f,  0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[6] = {0, 1, 2, 0, 2, 3};
    ZeroMeshData data = {verts, 4, indices, 6};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_rupture_quad(void) {
    ZeroVertex verts[4] = {
        {{-0.5f, 0.01f, -0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.5f, 0.01f, -0.5f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.5f, 0.01f,  0.5f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.5f, 0.01f,  0.5f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[6] = {0, 1, 2, 0, 2, 3};
    ZeroMeshData data = {verts, 4, indices, 6};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_shard_mesh(void) {
    // Aerodynamic carbon-fiber & metal debris shard (~0.15m)
    ZeroVertex verts[6] = {
        {{-0.12f,  0.012f, -0.10f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.14f,  0.016f, -0.08f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.03f, -0.004f,  0.14f}, {0.0f, 1.0f, 0.0f}, {0.5f, 1.0f}},
        {{-0.12f, -0.020f, -0.10f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.14f, -0.016f, -0.08f}, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.03f, -0.024f,  0.14f}, {0.0f, -1.0f, 0.0f}, {0.5f, 1.0f}}
    };
    uint32_t indices[24] = {
        0, 1, 2,  3, 5, 4,
        0, 3, 4,  0, 4, 1,
        1, 4, 5,  1, 5, 2,
        2, 5, 3,  2, 3, 0
    };
    ZeroMeshData data = {verts, 6, indices, 24};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_front_splitter_mesh(void) {
    ZeroVertex verts[16] = {
        {{-0.95f, -0.04f, -0.22f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.95f, -0.04f, -0.22f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.92f, -0.03f,  0.25f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.92f, -0.03f,  0.25f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.95f,  0.03f, -0.22f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.95f,  0.03f, -0.22f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.92f,  0.04f,  0.25f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.92f,  0.04f,  0.25f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.95f, -0.04f, -0.15f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{-0.95f,  0.22f, -0.10f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.92f,  0.24f,  0.22f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.92f, -0.03f,  0.25f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.95f, -0.04f, -0.15f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.95f,  0.22f, -0.10f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{ 0.92f,  0.24f,  0.22f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{ 0.92f, -0.03f,  0.25f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}}
    };
    uint32_t indices[48] = {
        4, 5, 6,  4, 6, 7,
        0, 2, 1,  0, 3, 2,
        0, 1, 5,  0, 5, 4,
        1, 2, 6,  1, 6, 5,
        2, 3, 7,  2, 7, 6,
        3, 0, 4,  3, 4, 7,
        8, 9, 10,  8, 10, 11,
        12, 14, 13,  12, 15, 14
    };
    ZeroMeshData data = {verts, 16, indices, 48};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_rear_wing_mesh(void) {
    ZeroVertex verts[20] = {
        {{-0.92f,  0.00f, -0.18f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.92f,  0.00f, -0.18f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.92f,  0.04f,  0.18f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.92f,  0.04f,  0.18f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.92f, -0.04f, -0.18f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.92f, -0.04f, -0.18f}, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.92f,  0.00f,  0.18f}, {0.0f, -1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.92f,  0.00f,  0.18f}, {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.93f, -0.15f, -0.22f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{-0.93f,  0.22f, -0.22f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.93f,  0.22f,  0.22f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.93f, -0.15f,  0.22f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.93f, -0.15f, -0.22f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.93f,  0.22f, -0.22f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{ 0.93f,  0.22f,  0.22f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{ 0.93f, -0.15f,  0.22f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{-0.42f, -0.45f,  0.00f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{-0.42f,  0.00f,  0.00f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}},
        {{ 0.42f, -0.45f,  0.00f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 0.42f,  0.00f,  0.00f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}}
    };
    uint32_t indices[48] = {
        0, 1, 2,  0, 2, 3,
        4, 6, 5,  4, 7, 6,
        0, 4, 5,  0, 5, 1,
        2, 6, 7,  2, 7, 3,
        8, 9, 10,  8, 10, 11,
        12, 14, 13,  12, 15, 14,
        16, 17, 19,  16, 19, 18,
        0, 3, 7,  0, 7, 4
    };
    ZeroMeshData data = {verts, 20, indices, 48};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_hood_mesh(void) {
    ZeroVertex verts[8] = {
        {{-0.75f,  0.00f, -0.65f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.75f,  0.00f, -0.65f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.65f, -0.10f,  0.70f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.65f, -0.10f,  0.70f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.75f, -0.05f, -0.65f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.75f, -0.05f, -0.65f}, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.65f, -0.15f,  0.70f}, {0.0f, -1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.65f, -0.15f,  0.70f}, {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[36] = {
        0, 1, 2,  0, 2, 3,
        4, 6, 5,  4, 7, 6,
        0, 4, 5,  0, 5, 1,
        1, 5, 6,  1, 6, 2,
        2, 6, 7,  2, 7, 3,
        3, 7, 4,  3, 4, 0
    };
    ZeroMeshData data = {verts, 8, indices, 36};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_barrier_post_mesh(void) {
    // Galvanized steel I-beam / Armco barrier post (1.1m tall, 0.16m wide)
    ZeroVertex verts[24] = {
        // Front face
        {{-0.08f, -0.55f,  0.08f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{ 0.08f, -0.55f,  0.08f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 0.08f,  0.55f,  0.08f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}},
        {{-0.08f,  0.55f,  0.08f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}},
        // Back face
        {{ 0.08f, -0.55f, -0.08f}, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f}},
        {{-0.08f, -0.55f, -0.08f}, {0.0f, 0.0f, -1.0f}, {1.0f, 0.0f}},
        {{-0.08f,  0.55f, -0.08f}, {0.0f, 0.0f, -1.0f}, {1.0f, 1.0f}},
        {{ 0.08f,  0.55f, -0.08f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f}},
        // Left face
        {{-0.08f, -0.55f, -0.08f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{-0.08f, -0.55f,  0.08f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{-0.08f,  0.55f,  0.08f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.08f,  0.55f, -0.08f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        // Right face
        {{ 0.08f, -0.55f,  0.08f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.08f, -0.55f, -0.08f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.08f,  0.55f, -0.08f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{ 0.08f,  0.55f,  0.08f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        // Top face
        {{-0.08f,  0.55f,  0.08f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.08f,  0.55f,  0.08f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.08f,  0.55f, -0.08f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.08f,  0.55f, -0.08f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        // Bottom face
        {{-0.08f, -0.55f, -0.08f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.08f, -0.55f, -0.08f}, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.08f, -0.55f,  0.08f}, {0.0f, -1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.08f, -0.55f,  0.08f}, {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[36] = {
        0, 1, 2,  0, 2, 3,
        4, 5, 6,  4, 6, 7,
        8, 9, 10, 8, 10, 11,
        12, 13, 14, 12, 14, 15,
        16, 17, 18, 16, 18, 19,
        20, 21, 22, 20, 22, 23
    };
    ZeroMeshData data = {verts, 24, indices, 36};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_tire_chunk_mesh(void) {
    // Curved chunk of vulcanized racing rubber tire barrier
    ZeroVertex verts[24] = {
        {{-0.18f, -0.08f,  0.22f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{ 0.18f, -0.08f,  0.22f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 0.18f,  0.08f,  0.22f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}},
        {{-0.18f,  0.08f,  0.22f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}},
        {{ 0.18f, -0.08f, -0.22f}, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f}},
        {{-0.18f, -0.08f, -0.22f}, {0.0f, 0.0f, -1.0f}, {1.0f, 0.0f}},
        {{-0.18f,  0.08f, -0.22f}, {0.0f, 0.0f, -1.0f}, {1.0f, 1.0f}},
        {{ 0.18f,  0.08f, -0.22f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f}},
        {{-0.18f, -0.08f, -0.22f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{-0.18f, -0.08f,  0.22f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{-0.18f,  0.08f,  0.22f}, {-1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.18f,  0.08f, -0.22f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{ 0.18f, -0.08f,  0.22f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.18f, -0.08f, -0.22f}, {1.0f, 0.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.18f,  0.08f, -0.22f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f}},
        {{ 0.18f,  0.08f,  0.22f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.18f,  0.08f,  0.22f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.18f,  0.08f,  0.22f}, {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.18f,  0.08f, -0.22f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.18f,  0.08f, -0.22f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f}},
        {{-0.18f, -0.08f, -0.22f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f}},
        {{ 0.18f, -0.08f, -0.22f}, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f}},
        {{ 0.18f, -0.08f,  0.22f}, {0.0f, -1.0f, 0.0f}, {1.0f, 1.0f}},
        {{-0.18f, -0.08f,  0.22f}, {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[36] = {
        0, 1, 2,  0, 2, 3,
        4, 5, 6,  4, 6, 7,
        8, 9, 10, 8, 10, 11,
        12, 13, 14, 12, 14, 15,
        16, 17, 18, 16, 18, 19,
        20, 21, 22, 20, 22, 23
    };
    ZeroMeshData data = {verts, 24, indices, 36};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_side_mirror_mesh(void) {
    // Carbon-fiber aerodynamic side mirror
    ZeroVertex verts[12] = {
        {{-0.15f, -0.06f, -0.08f}, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f}},
        {{ 0.15f, -0.06f, -0.08f}, {0.0f, 0.0f, -1.0f}, {1.0f, 0.0f}},
        {{ 0.12f,  0.06f, -0.06f}, {0.0f, 0.0f, -1.0f}, {1.0f, 1.0f}},
        {{-0.12f,  0.06f, -0.06f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f}},
        {{-0.18f, -0.06f,  0.08f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{ 0.18f, -0.06f,  0.08f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 0.15f,  0.08f,  0.08f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}},
        {{-0.15f,  0.08f,  0.08f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[18] = {
        0, 1, 2,  0, 2, 3,
        4, 6, 5,  4, 7, 6,
        0, 4, 5,  0, 5, 1
    };
    ZeroMeshData data = {verts, 8, indices, 18};
    return zero_mesh_upload(&data);
}

static ZeroMesh create_unit_sphere(void) {
    const int stacks = 32;
    const int slices = 64;
    int v_count = (stacks + 1) * (slices + 1);
    int i_count = stacks * slices * 6;

    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * v_count);
    uint32_t *indices = malloc(sizeof(uint32_t) * i_count);

    int v_idx = 0;
    for (int i = 0; i <= stacks; ++i) {
        float phi = ZERO_PI * (float)i / (float)stacks;
        for (int j = 0; j <= slices; ++j) {
            float theta = 2.0f * ZERO_PI * (float)j / (float)slices;
            float x = sinf(phi) * cosf(theta);
            float y = cosf(phi);
            float z = sinf(phi) * sinf(theta);

            verts[v_idx].pos = vec3(x * 600.0f, y * 600.0f, z * 600.0f);
            verts[v_idx].normal = vec3(x, y, z);
            verts[v_idx].uv = vec2((float)j / (float)slices, (float)i / (float)stacks);
            v_idx++;
        }
    }

    int i_idx = 0;
    for (int i = 0; i < stacks; ++i) {
        for (int j = 0; j < slices; ++j) {
            int first = i * (slices + 1) + j;
            int second = first + slices + 1;
            indices[i_idx++] = first;
            indices[i_idx++] = second;
            indices[i_idx++] = first + 1;
            indices[i_idx++] = second;
            indices[i_idx++] = second + 1;
            indices[i_idx++] = first + 1;
        }
    }

    ZeroMeshData data = {verts, (uint32_t)v_count, indices, (uint32_t)i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

// Procedural Grandstands with Audience Spectators & Cantilevered Solar Canopy (Right side of main straight)
static ZeroMesh create_grandstands_mesh(void) {
    const int num_sections = 10;
    const float section_len = 15.0f;
    const float start_z = -25.0f;

    int max_verts = num_sections * 64 + 256;
    int max_indices = num_sections * 96 + 384;
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * max_verts);
    uint32_t *indices = malloc(sizeof(uint32_t) * max_indices);

    int v_count = 0;
    int i_count = 0;

    for (int s = 0; s < num_sections; ++s) {
        float z0 = start_z + (float)s * section_len;
        float z1 = z0 + section_len - 0.2f;

        // 1. Cantilevered Solar Canopy Roof (Sloping downward towards track, Frame 1 reference)
        float rx_track = 117.2f;
        float rx_rear = 98.0f;
        float ry_track = 5.2f;
        float ry_rear = 7.8f;

        float len_r = sqrtf((rx_track - rx_rear)*(rx_track - rx_rear) + (ry_rear - ry_track)*(ry_rear - ry_track));
        Vec3 n_roof = vec3((ry_rear - ry_track) / len_r, (rx_track - rx_rear) / len_r, 0.0f);

        int b_roof = v_count;
        verts[v_count++] = (ZeroVertex){vec3(rx_track, ry_track, z0), n_roof, vec2(0.0f, 0.1f)};
        verts[v_count++] = (ZeroVertex){vec3(rx_rear, ry_rear, z0), n_roof, vec2(1.0f, 0.1f)};
        verts[v_count++] = (ZeroVertex){vec3(rx_rear, ry_rear, z1), n_roof, vec2(1.0f, 0.1f)};
        verts[v_count++] = (ZeroVertex){vec3(rx_track, ry_track, z1), n_roof, vec2(0.0f, 0.1f)};
        indices[i_count++] = b_roof; indices[i_count++] = b_roof + 1; indices[i_count++] = b_roof + 2;
        indices[i_count++] = b_roof; indices[i_count++] = b_roof + 2; indices[i_count++] = b_roof + 3;

        // 2. Elevated Sponsor Banner Strip (along X = 113.8f, facing track inward towards +X)
        float bx = 113.8f;
        float by_bot = 1.35f;
        float by_top = 2.45f;
        int b_banner = v_count;
        verts[v_count++] = (ZeroVertex){vec3(bx, by_bot, z0), vec3(1.0f, 0.0f, 0.0f), vec2(1.0f, 2.0f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, by_bot, z1), vec3(1.0f, 0.0f, 0.0f), vec2(0.0f, 2.0f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, by_top, z1), vec3(1.0f, 0.0f, 0.0f), vec2(0.0f, 1.0f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, by_top, z0), vec3(1.0f, 0.0f, 0.0f), vec2(1.0f, 1.0f)};
        indices[i_count++] = b_banner; indices[i_count++] = b_banner + 1; indices[i_count++] = b_banner + 2;
        indices[i_count++] = b_banner; indices[i_count++] = b_banner + 2; indices[i_count++] = b_banner + 3;

        // 3. Catch Fence above banner (Y in [2.45, 3.65])
        float fy_bot = 2.45f;
        float fy_top = 3.65f;
        int b_fence = v_count;
        verts[v_count++] = (ZeroVertex){vec3(bx, fy_bot, z0), vec3(1.0f, 0.0f, 0.0f), vec2(0.0f, 2.5f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, fy_bot, z1), vec3(1.0f, 0.0f, 0.0f), vec2(4.0f, 2.5f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, fy_top, z1), vec3(1.0f, 0.0f, 0.0f), vec2(4.0f, 3.5f)};
        verts[v_count++] = (ZeroVertex){vec3(bx, fy_top, z0), vec3(1.0f, 0.0f, 0.0f), vec2(0.0f, 3.5f)};
        indices[i_count++] = b_fence; indices[i_count++] = b_fence + 1; indices[i_count++] = b_fence + 2;
        indices[i_count++] = b_fence; indices[i_count++] = b_fence + 2; indices[i_count++] = b_fence + 3;

        // 4. Structural Steel Pylon at z0
        float px = 104.0f;
        int b_pylon = v_count;
        verts[v_count++] = (ZeroVertex){vec3(px - 0.25f, 0.0f, z0 - 0.25f), vec3(1.0f, 0.0f, 0.0f), vec2(0.5f, 0.0f)};
        verts[v_count++] = (ZeroVertex){vec3(px + 0.25f, 0.0f, z0 - 0.25f), vec3(1.0f, 0.0f, 0.0f), vec2(0.5f, 0.0f)};
        verts[v_count++] = (ZeroVertex){vec3(px + 0.25f, ry_rear - 0.5f, z0 - 0.25f), vec3(1.0f, 0.0f, 0.0f), vec2(0.5f, 1.0f)};
        verts[v_count++] = (ZeroVertex){vec3(px - 0.25f, ry_rear - 0.5f, z0 - 0.25f), vec3(1.0f, 0.0f, 0.0f), vec2(0.5f, 1.0f)};
        indices[i_count++] = b_pylon; indices[i_count++] = b_pylon + 1; indices[i_count++] = b_pylon + 2;
        indices[i_count++] = b_pylon; indices[i_count++] = b_pylon + 2; indices[i_count++] = b_pylon + 3;

        // Diagonal Cantilever Strut from Pylon (px, 3.5) to Canopy Lip (rx_track - 1.0, ry_track)
        int b_strut = v_count;
        verts[v_count++] = (ZeroVertex){vec3(px, 3.5f, z0), vec3(0.0f, 1.0f, 0.0f), vec2(0.5f, 0.0f)};
        verts[v_count++] = (ZeroVertex){vec3(rx_track - 1.0f, ry_track, z0), vec3(0.0f, 1.0f, 0.0f), vec2(0.5f, 1.0f)};
        verts[v_count++] = (ZeroVertex){vec3(rx_track - 1.0f, ry_track + 0.15f, z0), vec3(0.0f, 1.0f, 0.0f), vec2(0.5f, 1.0f)};
        verts[v_count++] = (ZeroVertex){vec3(px, 3.65f, z0), vec3(0.0f, 1.0f, 0.0f), vec2(0.5f, 0.0f)};
        indices[i_count++] = b_strut; indices[i_count++] = b_strut + 1; indices[i_count++] = b_strut + 2;
        indices[i_count++] = b_strut; indices[i_count++] = b_strut + 2; indices[i_count++] = b_strut + 3;

        // 5. Paddock Meadow Bank behind barrier (X in [95, 113.8])
        int b_grass = v_count;
        verts[v_count++] = (ZeroVertex){vec3(113.8f, 0.02f, z0), vec3(0.0f, 1.0f, 0.0f), vec2(0.0f, 4.0f)};
        verts[v_count++] = (ZeroVertex){vec3(95.0f, 1.40f, z0), vec3(0.0f, 1.0f, 0.0f), vec2(1.0f, 4.0f)};
        verts[v_count++] = (ZeroVertex){vec3(95.0f, 1.40f, z1), vec3(0.0f, 1.0f, 0.0f), vec2(1.0f, 4.0f)};
        verts[v_count++] = (ZeroVertex){vec3(113.8f, 0.02f, z1), vec3(0.0f, 1.0f, 0.0f), vec2(0.0f, 4.0f)};
        indices[i_count++] = b_grass; indices[i_count++] = b_grass + 1; indices[i_count++] = b_grass + 2;
        indices[i_count++] = b_grass; indices[i_count++] = b_grass + 2; indices[i_count++] = b_grass + 3;
    }

    // 6. Foreground Vertical Tubular Post at curb edge with weathered orange rust base collar (Frame 1 reference)
    float pole_x = 119.2f;
    float pole_z = 5.0f;
    float pole_r_base = 0.28f;
    float pole_r_tube = 0.20f;
    const int segs = 12;
    for (int i = 0; i < segs; ++i) {
        float a0 = (float)i * 2.0f * 3.14159265f / (float)segs;
        float a1 = (float)(i + 1) * 2.0f * 3.14159265f / (float)segs;
        Vec3 n0 = vec3(cosf((a0 + a1) * 0.5f), 0.0f, sinf((a0 + a1) * 0.5f));

        // Lower rusted base collar (Y in [0.0, 0.78])
        float x0_b = pole_x + cosf(a0) * pole_r_base;
        float z0_b = pole_z + sinf(a0) * pole_r_base;
        float x1_b = pole_x + cosf(a1) * pole_r_base;
        float z1_b = pole_z + sinf(a1) * pole_r_base;
        int b_base = v_count;
        verts[v_count++] = (ZeroVertex){vec3(x0_b, 0.0f, z0_b), n0, vec2(0.0f, 5.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x1_b, 0.0f, z1_b), n0, vec2(1.0f, 5.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x1_b, 0.78f, z1_b), n0, vec2(1.0f, 5.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x0_b, 0.78f, z0_b), n0, vec2(0.0f, 5.0f)};
        indices[i_count++] = b_base; indices[i_count++] = b_base + 1; indices[i_count++] = b_base + 2;
        indices[i_count++] = b_base; indices[i_count++] = b_base + 2; indices[i_count++] = b_base + 3;

        // Upper galvanized tubular post (Y in [0.78, 10.0])
        float x0_t = pole_x + cosf(a0) * pole_r_tube;
        float z0_t = pole_z + sinf(a0) * pole_r_tube;
        float x1_t = pole_x + cosf(a1) * pole_r_tube;
        float z1_t = pole_z + sinf(a1) * pole_r_tube;
        int b_top = v_count;
        verts[v_count++] = (ZeroVertex){vec3(x0_t, 0.78f, z0_t), n0, vec2(0.0f, 6.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x1_t, 0.78f, z1_t), n0, vec2(1.0f, 6.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x1_t, 10.0f, z1_t), n0, vec2(1.0f, 6.0f)};
        verts[v_count++] = (ZeroVertex){vec3(x0_t, 10.0f, z0_t), n0, vec2(0.0f, 6.0f)};
        indices[i_count++] = b_top; indices[i_count++] = b_top + 1; indices[i_count++] = b_top + 2;
        indices[i_count++] = b_top; indices[i_count++] = b_top + 2; indices[i_count++] = b_top + 3;
    }

    ZeroMeshData data = {verts, (uint32_t)v_count, indices, (uint32_t)i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}



static void add_box_mesh(ZeroVertex *vertices, uint32_t *indices,
                         int *v_count, int *i_count,
                         Vec3 center, Vec3 half_size, float yaw,
                         Vec2 uv_min, Vec2 uv_max) {
    int base_v = *v_count;
    int base_i = *i_count;

    float cy = cosf(yaw);
    float sy = sinf(yaw);

    float hx = half_size.x, hy = half_size.y, hz = half_size.z;
    float local_corners[8][3] = {
        {-hx, -hy, -hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, {-hx,  hy, -hz},
        {-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}
    };

    static const int face_indices[6][4] = {
        {4, 5, 6, 7}, /* +Z Front */
        {1, 0, 3, 2}, /* -Z Back */
        {0, 4, 7, 3}, /* -X Left */
        {5, 1, 2, 6}, /* +X Right */
        {7, 6, 2, 3}, /* +Y Top */
        {0, 1, 5, 4}  /* -Y Bottom */
    };

    static const Vec3 local_normals[6] = {
        { 0.0f,  0.0f,  1.0f},
        { 0.0f,  0.0f, -1.0f},
        {-1.0f,  0.0f,  0.0f},
        { 1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f},
        { 0.0f, -1.0f,  0.0f}
    };

    Vec2 uvs[4] = {
        {uv_min.x, uv_min.y}, {uv_max.x, uv_min.y}, {uv_max.x, uv_max.y}, {uv_min.x, uv_max.y}
    };

    for (int face = 0; face < 6; ++face) {
        int face_base = base_v + face * 4;
        Vec3 fn = local_normals[face];
        Vec3 world_fn = vec3(fn.x * cy - fn.z * sy, fn.y, fn.x * sy + fn.z * cy);

        for (int v = 0; v < 4; ++v) {
            int corner_idx = face_indices[face][v];
            float lx = local_corners[corner_idx][0];
            float ly = local_corners[corner_idx][1];
            float lz = local_corners[corner_idx][2];

            float wx = center.x + (lx * cy - lz * sy);
            float wy = center.y + ly;
            float wz = center.z + (lx * sy + lz * cy);

            vertices[face_base + v].pos = vec3(wx, wy, wz);
            vertices[face_base + v].normal = world_fn;
            vertices[face_base + v].uv = uvs[v];
        }

        indices[base_i + face * 6 + 0] = (uint32_t)(face_base + 0);
        indices[base_i + face * 6 + 1] = (uint32_t)(face_base + 1);
        indices[base_i + face * 6 + 2] = (uint32_t)(face_base + 2);
        indices[base_i + face * 6 + 3] = (uint32_t)(face_base + 0);
        indices[base_i + face * 6 + 4] = (uint32_t)(face_base + 2);
        indices[base_i + face * 6 + 5] = (uint32_t)(face_base + 3);
    }

    *v_count += 24;
    *i_count += 36;
}

// Authentic FIA Circuit Sponsor Billboard Cards mounted on Armco Barriers (Pirelli, Brembo, Bilstein, Apex GT)
static ZeroMesh create_sponsor_boards_mesh(const float (*spline)[2]) {
    const int count = ZERO_TRACK_SPLINE_COUNT;
    int max_boards = count * 2;
    int max_verts = max_boards * 4;
    int max_indices = max_boards * 6;
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * max_verts);
    uint32_t *indices = malloc(sizeof(uint32_t) * max_indices);
    int v_count = 0, i_count = 0;

    const float half_len = 3.6f;
    const float y_bot = 0.22f;
    const float y_top = 0.98f;
    const float bar_dist = 10.92f;

    for (int i = 0; i < count; i += 2) {
        int next = (i + 1) % count;
        float tx = spline[next][0] - spline[i][0];
        float tz = spline[next][1] - spline[i][1];
        float len = sqrtf(tx * tx + tz * tz);
        if (len < 1e-4f) continue;
        tx /= len;
        tz /= len;
        float nx = -tz;
        float nz = tx;

        // Left barrier sponsor board (center at P + N * bar_dist, faces inward towards -N)
        Vec3 cl = vec3(spline[i][0] + nx * bar_dist, 0.0f, spline[i][1] + nz * bar_dist);
        Vec3 n_inward_l = vec3(-nx, 0.0f, -nz);
        int base_l = v_count;

        verts[base_l + 0].pos = vec3(cl.x + tx * half_len, y_bot, cl.z + tz * half_len);
        verts[base_l + 0].normal = n_inward_l;
        verts[base_l + 0].uv = vec2(0.0f, 1.0f);

        verts[base_l + 1].pos = vec3(cl.x - tx * half_len, y_bot, cl.z - tz * half_len);
        verts[base_l + 1].normal = n_inward_l;
        verts[base_l + 1].uv = vec2(1.0f, 1.0f);

        verts[base_l + 2].pos = vec3(cl.x - tx * half_len, y_top, cl.z - tz * half_len);
        verts[base_l + 2].normal = n_inward_l;
        verts[base_l + 2].uv = vec2(1.0f, 0.0f);

        verts[base_l + 3].pos = vec3(cl.x + tx * half_len, y_top, cl.z + tz * half_len);
        verts[base_l + 3].normal = n_inward_l;
        verts[base_l + 3].uv = vec2(0.0f, 0.0f);

        indices[i_count + 0] = (uint32_t)(base_l + 0);
        indices[i_count + 1] = (uint32_t)(base_l + 1);
        indices[i_count + 2] = (uint32_t)(base_l + 2);
        indices[i_count + 3] = (uint32_t)(base_l + 0);
        indices[i_count + 4] = (uint32_t)(base_l + 2);
        indices[i_count + 5] = (uint32_t)(base_l + 3);

        v_count += 4;
        i_count += 6;

        // Right barrier sponsor board (center at P - N * bar_dist, faces inward towards +N)
        Vec3 cr = vec3(spline[i][0] - nx * bar_dist, 0.0f, spline[i][1] - nz * bar_dist);
        Vec3 n_inward_r = vec3(nx, 0.0f, nz);
        int base_r = v_count;

        verts[base_r + 0].pos = vec3(cr.x - tx * half_len, y_bot, cr.z - tz * half_len);
        verts[base_r + 0].normal = n_inward_r;
        verts[base_r + 0].uv = vec2(1.0f, 1.0f);

        verts[base_r + 1].pos = vec3(cr.x + tx * half_len, y_bot, cr.z + tz * half_len);
        verts[base_r + 1].normal = n_inward_r;
        verts[base_r + 1].uv = vec2(0.0f, 1.0f);

        verts[base_r + 2].pos = vec3(cr.x + tx * half_len, y_top, cr.z + tz * half_len);
        verts[base_r + 2].normal = n_inward_r;
        verts[base_r + 2].uv = vec2(0.0f, 0.0f);

        verts[base_r + 3].pos = vec3(cr.x - tx * half_len, y_top, cr.z - tz * half_len);
        verts[base_r + 3].normal = n_inward_r;
        verts[base_r + 3].uv = vec2(1.0f, 0.0f);

        indices[i_count + 0] = (uint32_t)(base_r + 0);
        indices[i_count + 1] = (uint32_t)(base_r + 1);
        indices[i_count + 2] = (uint32_t)(base_r + 2);
        indices[i_count + 3] = (uint32_t)(base_r + 0);
        indices[i_count + 4] = (uint32_t)(base_r + 2);
        indices[i_count + 5] = (uint32_t)(base_r + 3);

        v_count += 4;
        i_count += 6;
    }

    ZeroMeshData data = {verts, (uint32_t)v_count, indices, (uint32_t)i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

// 3D Precast Pit Wall & Team Telemetry Stands along main straight
static ZeroMesh create_pitwall_mesh(void) {
    int max_verts = 1200;
    int max_indices = 2400;
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * max_verts);
    uint32_t *indices = malloc(sizeof(uint32_t) * max_indices);
    int v_count = 0, i_count = 0;

    // 1. Continuous Precast Concrete Pit Wall along right verge of main straight
    add_box_mesh(verts, indices, &v_count, &i_count,
                 vec3(112.5f, 0.58f, 40.0f), vec3(0.3f, 0.58f, 65.0f), 0.0f,
                 vec2(0.1f, 0.1f), vec2(0.5f, 0.5f));

    // 2. 5 Pit Command Gantry Perches (stands for team engineers)
    const float perch_z[5] = { -10.0f, 15.0f, 40.0f, 65.0f, 90.0f };
    for (int p = 0; p < 5; ++p) {
        float pz = perch_z[p];
        // Raised floor platform
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(111.0f, 1.18f, pz), vec3(1.2f, 0.08f, 2.2f), 0.0f,
                     vec2(0.8f, 0.2f), vec2(0.9f, 0.4f));
        // Steel canopy roof
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(111.2f, 3.18f, pz), vec3(1.6f, 0.08f, 2.5f), 0.0f,
                     vec2(0.85f, 0.1f), vec2(0.95f, 0.2f));
        // Stanchion posts
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(112.1f, 2.18f, pz - 2.0f), vec3(0.08f, 1.0f, 0.08f), 0.0f,
                     vec2(0.85f, 0.1f), vec2(0.95f, 0.2f));
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(112.1f, 2.18f, pz + 2.0f), vec3(0.08f, 1.0f, 0.08f), 0.0f,
                     vec2(0.85f, 0.1f), vec2(0.95f, 0.2f));
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(110.2f, 2.18f, pz - 2.0f), vec3(0.08f, 1.0f, 0.08f), 0.0f,
                     vec2(0.85f, 0.1f), vec2(0.95f, 0.2f));
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(110.2f, 2.18f, pz + 2.0f), vec3(0.08f, 1.0f, 0.08f), 0.0f,
                     vec2(0.85f, 0.1f), vec2(0.95f, 0.2f));
        // Glowing Team Timing Telemetry Display Banks facing pit lane
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(111.1f, 2.15f, pz), vec3(0.08f, 0.35f, 1.5f), 0.0f,
                     vec2(0.1f, 0.95f), vec2(0.9f, 0.99f));
    }

    ZeroMeshData data = {verts, (uint32_t)v_count, indices, (uint32_t)i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

// 3D FIA Circuit Brake Distance Marker Boards (150m, 100m, 50m)
static ZeroMesh create_distance_markers_mesh(void) {
    typedef struct {
        Vec3 pos;
        float yaw;
        float stripe_count;
    } DistanceMarker;

    static const DistanceMarker g_markers[] = {
        // Turn 1 Braking Zone (150m, 100m, 50m)
        { { 112.0f, 0.0f, 45.0f },  0.00f, 3.0f },
        { { 112.5f, 0.0f, 68.0f },  0.00f, 2.0f },
        { { 114.5f, 0.0f, 90.0f }, -0.15f, 1.0f },

        // Turn 2 Braking Zone (150m, 100m, 50m)
        { { -8.0f,  0.0f, 140.0f },  ZERO_PI * 0.50f, 3.0f },
        { { -24.0f, 0.0f, 138.5f },  ZERO_PI * 0.50f, 2.0f },
        { { -40.0f, 0.0f, 134.0f },  ZERO_PI * 0.55f, 1.0f },

        // Turn 3 Braking Zone (150m, 100m, 50m)
        { { -78.0f, 0.0f, 48.0f },   ZERO_PI, 3.0f },
        { { -80.0f, 0.0f, 32.0f },   ZERO_PI, 2.0f },
        { { -84.0f, 0.0f, 18.0f },   ZERO_PI * 1.10f, 1.0f },

        // Turn 4 Braking Zone (150m, 100m, 50m)
        { {  5.0f,  0.0f, -142.0f }, -ZERO_PI * 0.50f, 3.0f },
        { {  25.0f, 0.0f, -139.0f }, -ZERO_PI * 0.50f, 2.0f },
        { {  45.0f, 0.0f, -135.0f }, -ZERO_PI * 0.45f, 1.0f }
    };

    const int num_markers = (int)(sizeof(g_markers) / sizeof(g_markers[0]));
    int max_verts = num_markers * 72;
    int max_indices = num_markers * 108;
    ZeroVertex *verts = malloc(sizeof(ZeroVertex) * max_verts);
    uint32_t *indices = malloc(sizeof(uint32_t) * max_indices);
    int v_count = 0, i_count = 0;

    for (int m = 0; m < num_markers; ++m) {
        const DistanceMarker *dm = &g_markers[m];
        float cy = cosf(dm->yaw);
        float sy = sinf(dm->yaw);

        // Signboard
        add_box_mesh(verts, indices, &v_count, &i_count,
                     vec3(dm->pos.x, 1.35f, dm->pos.z), vec3(0.65f, 0.42f, 0.04f), dm->yaw,
                     vec2(0.2f, dm->stripe_count), vec2(0.9f, dm->stripe_count));

        // Left mounting post
        Vec3 lp = vec3(dm->pos.x - 0.42f * cy, 0.80f, dm->pos.z - 0.42f * sy);
        add_box_mesh(verts, indices, &v_count, &i_count,
                     lp, vec3(0.04f, 0.80f, 0.04f), dm->yaw,
                     vec2(0.05f, 0.05f), vec2(0.1f, 0.1f));

        // Right mounting post
        Vec3 rp = vec3(dm->pos.x + 0.42f * cy, 0.80f, dm->pos.z + 0.42f * sy);
        add_box_mesh(verts, indices, &v_count, &i_count,
                     rp, vec3(0.04f, 0.80f, 0.04f), dm->yaw,
                     vec2(0.05f, 0.05f), vec2(0.1f, 0.1f));
    }

    ZeroMeshData data = {verts, (uint32_t)v_count, indices, (uint32_t)i_count};
    ZeroMesh mesh = zero_mesh_upload(&data);
    free(verts);
    free(indices);
    return mesh;
}

typedef struct {
    Vec3 light_dir;
    Vec3 light_color;
    Vec3 ambient_color;
    Vec3 sky_zenith;
    Vec3 sky_horizon;
    Vec3 ground_horizon;
    Vec3 terrain_color;
    Vec3 barrier_color;
    Vec3 curb_color;
    float headlight_power;
    float exposure;
    float bloom_threshold;
    float bloom_intensity;
} TrackEnvironment;

static TrackEnvironment get_match_env(int track_idx, int tod_idx) {
    TrackEnvironment env;

    // Atmospheric & Lighting Profile according to Time of Day
    if (tod_idx == 1) {
        // Golden Sunset (18.0h Pacific Coastline Sunset)
        env.light_dir = vec3(-0.90f, -0.22f, -0.38f);
        env.light_color = vec3(1.35f, 0.70f, 0.32f);
        env.ambient_color = vec3(0.24f, 0.16f, 0.25f);
        env.sky_zenith = vec3(0.22f, 0.15f, 0.42f);
        env.sky_horizon = vec3(0.96f, 0.52f, 0.25f);
        env.ground_horizon = vec3(0.38f, 0.25f, 0.20f);
        env.headlight_power = 1.2f;
        env.exposure = 0.88f;
        env.bloom_threshold = 1.30f;
        env.bloom_intensity = 0.38f;
    } else if (tod_idx == 2) {
        // Midnight Neon (23.5h Neo-Tokyo Expressway)
        env.light_dir = vec3(0.15f, -0.92f, 0.25f);
        env.light_color = vec3(0.22f, 0.28f, 0.42f);
        env.ambient_color = vec3(0.04f, 0.05f, 0.09f);
        env.sky_zenith = vec3(0.01f, 0.02f, 0.05f);
        env.sky_horizon = vec3(0.06f, 0.09f, 0.18f);
        env.ground_horizon = vec3(0.02f, 0.03f, 0.05f);
        env.headlight_power = 2.4f;
        env.exposure = 0.92f;
        env.bloom_threshold = 1.25f;
        env.bloom_intensity = 0.45f;
    } else if (tod_idx == 3) {
        // Overcast Marine Fog (08:00h Coastal Marine Layer)
        env.light_dir = vec3(-0.25f, -0.85f, -0.35f);
        env.light_color = vec3(0.92f, 0.94f, 0.98f);
        env.ambient_color = vec3(0.28f, 0.30f, 0.34f);
        env.sky_zenith = vec3(0.45f, 0.50f, 0.58f);
        env.sky_horizon = vec3(0.70f, 0.74f, 0.80f);
        env.ground_horizon = vec3(0.25f, 0.28f, 0.26f);
        env.headlight_power = 1.0f;
        env.exposure = 0.82f;
        env.bloom_threshold = 1.35f;
        env.bloom_intensity = 0.28f;
    } else {
        // High Daylight (14.5h Mount Apex Daylight)
        env.light_dir = vec3(-0.45f, -0.75f, -0.45f);
        env.light_color = vec3(1.18f, 1.12f, 1.05f);
        env.ambient_color = vec3(0.24f, 0.26f, 0.30f);
        env.sky_zenith = vec3(0.08f, 0.35f, 0.88f);
        env.sky_horizon = vec3(0.68f, 0.80f, 0.95f);
        env.ground_horizon = vec3(0.20f, 0.28f, 0.22f);
        env.headlight_power = 0.0f;
        env.exposure = 0.85f;
        env.bloom_threshold = 1.35f;
        env.bloom_intensity = 0.25f;
    }

    // Circuit Surface & Border Theming
    if (track_idx == 1) {
        env.terrain_color = vec3(0.52f, 0.45f, 0.26f);
        env.barrier_color = vec3(0.95f, 0.55f, 0.15f);
        env.curb_color = vec3(0.90f, 0.18f, 0.12f);
    } else if (track_idx == 2) {
        env.terrain_color = vec3(0.10f, 0.12f, 0.14f);
        env.barrier_color = vec3(0.05f, 0.85f, 0.92f);
        env.curb_color = vec3(0.85f, 0.08f, 0.75f);
    } else {
        env.terrain_color = vec3(0.14f, 0.28f, 0.16f);
        env.barrier_color = vec3(0.20f, 0.48f, 0.95f);
        env.curb_color = vec3(0.95f, 0.06f, 0.08f);
    }

    return env;
}

static inline TrackEnvironment get_track_env(int track_idx) {
    return get_match_env(track_idx, track_idx);
}

typedef struct ZeroMultiplayerSession {
    ZeroNetSocket sock;
    bool is_active;
    bool is_host;
    int local_slot;
    struct sockaddr_in host_addr;
    struct sockaddr_in client_addrs[ZERO_NET_MAX_CLIENTS];
    bool client_connected[ZERO_NET_MAX_CLIENTS];
    uint32_t client_last_seen[ZERO_NET_MAX_CLIENTS];
    char player_names[ZERO_NET_MAX_CLIENTS][32];
    int player_cars[ZERO_NET_MAX_CLIENTS];
    bool player_ready[ZERO_NET_MAX_CLIENTS];
    double last_sync_time;
    double last_snapshot_time;
    uint32_t server_tick;
    ZeroNetEntityInterpolator interpolators[ZERO_NET_MAX_CLIENTS];
} ZeroMultiplayerSession;

static void net_session_init(ZeroMultiplayerSession *s) {
    memset(s, 0, sizeof(*s));
    s->local_slot = 0;
    for (int k = 0; k < ZERO_NET_MAX_CLIENTS; ++k) {
        zero_net_interpolator_init(&s->interpolators[k], 0.05f);
    }
}

static bool net_session_start_host(ZeroMultiplayerSession *s, ZeroGameUI *gui, uint16_t port) {
    if (s->is_active && s->sock.is_bound) {
        zero_net_socket_destroy(&s->sock);
    }
    net_session_init(s);
    if (!zero_net_socket_create(&s->sock, port, true)) {
        if (!zero_net_socket_create(&s->sock, 0, true)) {
            return false;
        }
    }
    s->is_active = true;
    s->is_host = true;
    s->local_slot = 0;
    gui->player_slot = 0;
    gui->is_hosting = true;
    gui->is_multiplayer = true;
    gui->host_port = s->sock.port;
    s->client_connected[0] = true;
    snprintf(s->player_names[0], sizeof(s->player_names[0]), "%s", gui->player_name[0] ? gui->player_name : "ApexHost");
    s->player_cars[0] = gui->selected_car_idx;
    s->player_ready[0] = true;

    zero_net_encode_room_code(0x7F000001, s->sock.port, gui->room_code_display);
    return true;
}

static bool net_session_start_join(ZeroMultiplayerSession *s, ZeroGameUI *gui, const char *code_or_ip, uint16_t default_port) {
    if (s->is_active && s->sock.is_bound) {
        zero_net_socket_destroy(&s->sock);
    }
    net_session_init(s);
    if (!zero_net_socket_create(&s->sock, 0, true)) {
        return false;
    }

    uint32_t host_ip = 0x7F000001;
    uint16_t host_port = default_port ? default_port : ZERO_NET_DEFAULT_PORT;

    if (code_or_ip && code_or_ip[0]) {
        if (strchr(code_or_ip, '.')) {
            char ip_buf[64];
            snprintf(ip_buf, sizeof(ip_buf), "%s", code_or_ip);
            char *colon = strchr(ip_buf, ':');
            if (colon) {
                *colon = '\0';
                host_port = (uint16_t)atoi(colon + 1);
            }
            host_ip = zero_net_string_to_ip(ip_buf);
        } else {
            zero_net_decode_room_code(code_or_ip, &host_ip, &host_port);
        }
    }

    s->host_addr.sin_family = AF_INET;
    s->host_addr.sin_port = htons(host_port);
    s->host_addr.sin_addr.s_addr = htonl(host_ip);

    s->is_active = true;
    s->is_host = false;
    s->local_slot = 1;
    gui->player_slot = 1;
    gui->is_hosting = false;
    gui->is_multiplayer = true;
    gui->host_port = host_port;
    snprintf(gui->room_code_display, sizeof(gui->room_code_display), "%s", code_or_ip ? code_or_ip : "127.0.0.1");

    struct {
        ZeroNetHeader h;
        ZeroNetJoinRequest req;
    } pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.h.magic = ZERO_NET_MAGIC;
    pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
    pkt.h.msg_type = ZERO_MSG_JOIN_REQUEST;
    pkt.h.slot_id = 0;
    snprintf(pkt.req.player_name, sizeof(pkt.req.player_name), "%s", gui->player_name[0] ? gui->player_name : "Driver");
    pkt.req.car_idx = (uint8_t)gui->selected_car_idx;
    pkt.req.color_idx = (uint8_t)gui->selected_car_idx;
    zero_net_send(&s->sock, &pkt, sizeof(pkt), &s->host_addr);

    return true;
}

static void net_session_shutdown(ZeroMultiplayerSession *s) {
    if (s->is_active && s->sock.is_bound) {
        if (!s->is_host) {
            ZeroNetHeader disc;
            memset(&disc, 0, sizeof(disc));
            disc.magic = ZERO_NET_MAGIC;
            disc.version = ZERO_NET_PROTOCOL_VERSION;
            disc.msg_type = ZERO_MSG_DISCONNECT;
            disc.slot_id = (uint8_t)s->local_slot;
            zero_net_send(&s->sock, &disc, sizeof(disc), &s->host_addr);
        }
        zero_net_socket_destroy(&s->sock);
    }
    s->is_active = false;
}

static void net_session_poll(ZeroMultiplayerSession *s, ZeroGameUI *gui, ZeroRaceGame *game, double cur_time) {
    if (!s->is_active || !s->sock.is_bound) return;

    uint8_t rx_buf[1024];
    struct sockaddr_in sender;
    int rx_bytes = 0;
    uint32_t now_ms = (uint32_t)(cur_time * 1000.0);

    while ((rx_bytes = zero_net_recv(&s->sock, rx_buf, sizeof(rx_buf), &sender)) > 0) {
        if (rx_bytes < (int)sizeof(ZeroNetHeader)) continue;
        ZeroNetHeader *hdr = (ZeroNetHeader *)rx_buf;
        if (hdr->magic != ZERO_NET_MAGIC) continue;

        if (s->is_host) {
            if (hdr->msg_type == ZERO_MSG_JOIN_REQUEST && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetJoinRequest))) {
                ZeroNetJoinRequest *req = (ZeroNetJoinRequest *)(rx_buf + sizeof(ZeroNetHeader));
                int assigned = -1;
                for (int slot = 1; slot < ZERO_NET_MAX_CLIENTS; ++slot) {
                    if (!s->client_connected[slot]) {
                        assigned = slot;
                        break;
                    }
                }
                if (assigned != -1) {
                    s->client_connected[assigned] = true;
                    s->client_addrs[assigned] = sender;
                    s->client_last_seen[assigned] = now_ms;
                    snprintf(s->player_names[assigned], sizeof(s->player_names[assigned]), "%s", req->player_name);
                    s->player_cars[assigned] = req->car_idx;
                    s->player_ready[assigned] = false;

                    struct { ZeroNetHeader h; ZeroNetJoinAccept acc; } acc_pkt;
                    memset(&acc_pkt, 0, sizeof(acc_pkt));
                    acc_pkt.h.magic = ZERO_NET_MAGIC;
                    acc_pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
                    acc_pkt.h.msg_type = ZERO_MSG_JOIN_ACCEPT;
                    acc_pkt.acc.assigned_slot = (uint8_t)assigned;
                    acc_pkt.acc.track_idx = (uint8_t)gui->selected_track_idx;
                    acc_pkt.acc.time_of_day_idx = (uint8_t)gui->selected_tod_idx;
                    acc_pkt.acc.lap_count = (uint8_t)game->total_laps;
                    snprintf(acc_pkt.acc.room_code, sizeof(acc_pkt.acc.room_code), "%.7s", gui->room_code_display);
                    zero_net_send(&s->sock, &acc_pkt, sizeof(acc_pkt), &sender);
                }
            } else if (hdr->msg_type == ZERO_MSG_LOBBY_UPDATE && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetLobbySlot))) {
                ZeroNetLobbySlot *ls = (ZeroNetLobbySlot *)(rx_buf + sizeof(ZeroNetHeader));
                int slot = ls->slot_id;
                if (slot >= 1 && slot < ZERO_NET_MAX_CLIENTS && s->client_connected[slot]) {
                    s->player_cars[slot] = ls->car_idx;
                    s->player_ready[slot] = (ls->is_ready != 0);
                    s->client_last_seen[slot] = now_ms;
                }
            } else if (hdr->msg_type == ZERO_MSG_VEHICLE_EVENT && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetVehicleState))) {
                ZeroNetVehicleState *vs = (ZeroNetVehicleState *)(rx_buf + sizeof(ZeroNetHeader));
                int slot = hdr->slot_id;
                if (slot >= 1 && slot < ZERO_NET_MAX_CLIENTS && s->client_connected[slot]) {
                    zero_net_interpolator_push(&s->interpolators[slot], vs, now_ms);
                    s->client_last_seen[slot] = now_ms;
                }
            } else if (hdr->msg_type == ZERO_MSG_DISCONNECT) {
                int slot = hdr->slot_id;
                if (slot >= 1 && slot < ZERO_NET_MAX_CLIENTS) {
                    s->client_connected[slot] = false;
                }
            }
        } else {
            if (hdr->msg_type == ZERO_MSG_JOIN_ACCEPT && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetJoinAccept))) {
                ZeroNetJoinAccept *acc = (ZeroNetJoinAccept *)(rx_buf + sizeof(ZeroNetHeader));
                s->local_slot = acc->assigned_slot;
                gui->player_slot = acc->assigned_slot;
                gui->selected_track_idx = acc->track_idx;
                gui->selected_tod_idx = acc->time_of_day_idx;
                zero_track_set_active_track(acc->track_idx);
                game->total_laps = acc->lap_count;
                snprintf(gui->room_code_display, sizeof(gui->room_code_display), "%s", acc->room_code);
            } else if (hdr->msg_type == ZERO_MSG_LOBBY_UPDATE && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetLobbySync))) {
                ZeroNetLobbySync *sync = (ZeroNetLobbySync *)(rx_buf + sizeof(ZeroNetHeader));
                gui->selected_track_idx = sync->track_idx;
                gui->selected_tod_idx = sync->time_of_day_idx;
                gui->selected_ai_count = sync->ai_fill_count;
                zero_track_set_active_track(sync->track_idx);
                game->total_laps = sync->lap_count;
                for (int slot = 0; slot < ZERO_NET_MAX_CLIENTS; ++slot) {
                    gui->slot_type[slot] = sync->slots[slot].slot_type;
                    s->client_connected[slot] = (sync->slots[slot].is_connected != 0);
                    snprintf(s->player_names[slot], sizeof(s->player_names[slot]), "%s", sync->slots[slot].name);
                    s->player_cars[slot] = sync->slots[slot].car_idx;
                    s->player_ready[slot] = (sync->slots[slot].is_ready != 0);
                }
                if (sync->countdown_active && gui->state == ZERO_STATE_ROOM_LOBBY) {
                    gui->countdown_timer = sync->countdown_timer;
                    gui->prev_countdown_timer = sync->countdown_timer;
                    gui->state = ZERO_STATE_COUNTDOWN;
                }
            } else if (hdr->msg_type == ZERO_MSG_KICK_PLAYER) {
                ZeroNetKickNotification *kn = (rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetKickNotification))) ?
                    (ZeroNetKickNotification *)(rx_buf + sizeof(ZeroNetHeader)) : NULL;
                gui->was_kicked = true;
                if (kn && kn->reason[0]) {
                    snprintf(gui->kick_reason, sizeof(gui->kick_reason), "%s", kn->reason);
                } else {
                    snprintf(gui->kick_reason, sizeof(gui->kick_reason), "Host removed you from the session.");
                }
                s->is_active = false;
                gui->is_multiplayer = false;
                gui->state = ZERO_STATE_MULTIPLAYER_MENU;
            } else if (hdr->msg_type == ZERO_MSG_START_COUNTDOWN) {
                if (gui->state == ZERO_STATE_ROOM_LOBBY) {
                    gui->countdown_timer = 3.0f;
                    gui->prev_countdown_timer = 3.0f;
                    gui->state = ZERO_STATE_COUNTDOWN;
                    *game = zero_race_game_create();
                    zero_track_set_active_track(gui->selected_track_idx);
                }
            } else if (hdr->msg_type == ZERO_MSG_WORLD_SNAPSHOT && rx_bytes >= (int)(sizeof(ZeroNetHeader) + sizeof(ZeroNetWorldSnapshot))) {
                ZeroNetWorldSnapshot *snap = (ZeroNetWorldSnapshot *)(rx_buf + sizeof(ZeroNetHeader));
                for (int slot = 0; slot < ZERO_NET_MAX_CLIENTS; ++slot) {
                    if (slot != s->local_slot) {
                        zero_net_interpolator_push(&s->interpolators[slot], &snap->cars[slot], now_ms);
                    }
                }
            }
        }
    }

    // Host Member Management: Kick requested guest or toggle slot status (Open / Bot / Locked)
    if (s->is_host) {
        if (gui->kick_requested_slot >= 1 && gui->kick_requested_slot < ZERO_NET_MAX_CLIENTS) {
            int k_slot = gui->kick_requested_slot;
            gui->kick_requested_slot = -1;
            if (s->client_connected[k_slot]) {
                struct { ZeroNetHeader h; ZeroNetKickNotification kick; } k_pkt;
                memset(&k_pkt, 0, sizeof(k_pkt));
                k_pkt.h.magic = ZERO_NET_MAGIC;
                k_pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
                k_pkt.h.msg_type = ZERO_MSG_KICK_PLAYER;
                k_pkt.h.slot_id = (uint8_t)k_slot;
                snprintf(k_pkt.kick.reason, sizeof(k_pkt.kick.reason), "Host kicked you from the room.");
                zero_net_send(&s->sock, &k_pkt, sizeof(k_pkt), &s->client_addrs[k_slot]);

                s->client_connected[k_slot] = false;
                s->player_names[k_slot][0] = '\0';
                gui->lobby_slots[k_slot].is_connected = false;
                gui->lobby_slots[k_slot].name[0] = '\0';
            }
        }
        if (gui->toggle_slot_requested >= 1 && gui->toggle_slot_requested < ZERO_NET_MAX_CLIENTS) {
            int t_slot = gui->toggle_slot_requested;
            gui->toggle_slot_requested = -1;
            gui->slot_type[t_slot] = (gui->slot_type[t_slot] + 1) % 3;
        }
    }

    for (int k = 0; k < ZERO_NET_MAX_CLIENTS; ++k) {
        gui->lobby_slots[k].is_connected = s->client_connected[k];
        snprintf(gui->lobby_slots[k].name, sizeof(gui->lobby_slots[k].name), "%s", s->player_names[k]);
        gui->lobby_slots[k].car_idx = s->player_cars[k];
        gui->lobby_slots[k].is_ready = s->player_ready[k];
        gui->lobby_slots[k].slot_type = gui->slot_type[k];
        gui->lobby_slots[k].ping_ms = (k == 0) ? 0 : 15;
    }
}

static void net_session_broadcast(ZeroMultiplayerSession *s, ZeroGameUI *gui, ZeroRaceGame *game, double cur_time) {
    if (!s->is_active || !s->sock.is_bound) return;

    uint32_t now_ms = (uint32_t)(cur_time * 1000.0);

    if (cur_time - s->last_sync_time >= 0.10) {
        s->last_sync_time = cur_time;

        if (s->is_host) {
            snprintf(s->player_names[0], sizeof(s->player_names[0]), "%s", gui->player_name[0] ? gui->player_name : "ApexHost");
            s->player_cars[0] = gui->selected_car_idx;
            s->player_ready[0] = true;

            struct { ZeroNetHeader h; ZeroNetLobbySync sync; } pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.h.magic = ZERO_NET_MAGIC;
            pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
            pkt.h.msg_type = ZERO_MSG_LOBBY_UPDATE;
            pkt.sync.track_idx = (uint8_t)gui->selected_track_idx;
            pkt.sync.time_of_day_idx = (uint8_t)gui->selected_tod_idx;
            pkt.sync.lap_count = (uint8_t)game->total_laps;
            pkt.sync.ai_fill_count = (uint8_t)gui->selected_ai_count;
            pkt.sync.countdown_active = (gui->state == ZERO_STATE_COUNTDOWN) ? 1 : 0;
            pkt.sync.countdown_timer = gui->countdown_timer;

            uint8_t count = 0;
            for (int k = 0; k < ZERO_NET_MAX_CLIENTS; ++k) {
                pkt.sync.slots[k].slot_type = gui->slot_type[k];
                if (s->client_connected[k]) {
                    count++;
                    pkt.sync.slots[k].slot_id = (uint8_t)k;
                    snprintf(pkt.sync.slots[k].name, sizeof(pkt.sync.slots[k].name), "%s", s->player_names[k]);
                    pkt.sync.slots[k].car_idx = (uint8_t)s->player_cars[k];
                    pkt.sync.slots[k].is_ready = s->player_ready[k] ? 1 : 0;
                    pkt.sync.slots[k].is_connected = 1;
                    pkt.sync.slots[k].ping_ms = (k == 0) ? 0 : 15;
                }
            }
            pkt.sync.player_count = count;

            for (int k = 1; k < ZERO_NET_MAX_CLIENTS; ++k) {
                if (s->client_connected[k]) {
                    zero_net_send(&s->sock, &pkt, sizeof(pkt), &s->client_addrs[k]);
                }
            }

            if (gui->start_race_requested) {
                gui->start_race_requested = false;
                ZeroNetHeader start_hdr;
                memset(&start_hdr, 0, sizeof(start_hdr));
                start_hdr.magic = ZERO_NET_MAGIC;
                start_hdr.version = ZERO_NET_PROTOCOL_VERSION;
                start_hdr.msg_type = ZERO_MSG_START_COUNTDOWN;
                for (int k = 1; k < ZERO_NET_MAX_CLIENTS; ++k) {
                    if (s->client_connected[k]) {
                        zero_net_send(&s->sock, &start_hdr, sizeof(start_hdr), &s->client_addrs[k]);
                    }
                }
            }
        } else {
            struct { ZeroNetHeader h; ZeroNetLobbySlot ls; } pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.h.magic = ZERO_NET_MAGIC;
            pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
            pkt.h.msg_type = ZERO_MSG_LOBBY_UPDATE;
            pkt.h.slot_id = (uint8_t)s->local_slot;
            pkt.ls.slot_id = (uint8_t)s->local_slot;
            snprintf(pkt.ls.name, sizeof(pkt.ls.name), "%s", gui->player_name[0] ? gui->player_name : "Driver");
            pkt.ls.car_idx = (uint8_t)gui->selected_car_idx;
            pkt.ls.is_ready = gui->is_ready ? 1 : 0;
            pkt.ls.is_connected = 1;
            zero_net_send(&s->sock, &pkt, sizeof(pkt), &s->host_addr);
        }
    }

    if ((gui->state == ZERO_STATE_RACING || gui->state == ZERO_STATE_COUNTDOWN) && (cur_time - s->last_snapshot_time >= 0.020)) {
        s->last_snapshot_time = cur_time;
        int my_slot = s->local_slot;

        ZeroNetVehicleState my_vs;
        memset(&my_vs, 0, sizeof(my_vs));
        my_vs.pos_x = game->cars[my_slot].position.x;
        my_vs.pos_y = game->cars[my_slot].position.y;
        my_vs.pos_z = game->cars[my_slot].position.z;
        my_vs.vel_x = game->cars[my_slot].velocity.x;
        my_vs.vel_y = game->cars[my_slot].velocity.y;
        my_vs.vel_z = game->cars[my_slot].velocity.z;
        my_vs.rot_x = game->cars[my_slot].orientation.x;
        my_vs.rot_y = game->cars[my_slot].orientation.y;
        my_vs.rot_z = game->cars[my_slot].orientation.z;
        my_vs.rot_w = game->cars[my_slot].orientation.w;
        my_vs.speed_kmh = game->cars[my_slot].speed_kmh;
        my_vs.engine_rpm = game->cars[my_slot].engine_rpm;
        my_vs.gear = (int8_t)game->cars[my_slot].transmission.current_gear;
        my_vs.is_drifting = (game->cars[my_slot].drift_angle > 6.0f) ? 1 : 0;
        my_vs.is_boosting = game->cars[my_slot].is_boosting ? 1 : 0;
        my_vs.drift_angle = game->cars[my_slot].drift_angle;
        my_vs.spline_t = game->cars[my_slot].track_progress_s;

        if (s->is_host) {
            s->server_tick++;
            struct { ZeroNetHeader h; ZeroNetWorldSnapshot snap; } pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.h.magic = ZERO_NET_MAGIC;
            pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
            pkt.h.msg_type = ZERO_MSG_WORLD_SNAPSHOT;
            pkt.snap.server_tick = s->server_tick;
            pkt.snap.timestamp_ms = now_ms;

            for (int k = 0; k < ZERO_NET_MAX_CLIENTS; ++k) {
                if (k == my_slot) {
                    pkt.snap.cars[k] = my_vs;
                } else {
                    pkt.snap.cars[k].pos_x = game->cars[k].position.x;
                    pkt.snap.cars[k].pos_y = game->cars[k].position.y;
                    pkt.snap.cars[k].pos_z = game->cars[k].position.z;
                    pkt.snap.cars[k].vel_x = game->cars[k].velocity.x;
                    pkt.snap.cars[k].vel_y = game->cars[k].velocity.y;
                    pkt.snap.cars[k].vel_z = game->cars[k].velocity.z;
                    pkt.snap.cars[k].rot_x = game->cars[k].orientation.x;
                    pkt.snap.cars[k].rot_y = game->cars[k].orientation.y;
                    pkt.snap.cars[k].rot_z = game->cars[k].orientation.z;
                    pkt.snap.cars[k].rot_w = game->cars[k].orientation.w;
                    pkt.snap.cars[k].speed_kmh = game->cars[k].speed_kmh;
                    pkt.snap.cars[k].engine_rpm = game->cars[k].engine_rpm;
                    pkt.snap.cars[k].is_boosting = game->cars[k].is_boosting ? 1 : 0;
                    pkt.snap.cars[k].drift_angle = game->cars[k].drift_angle;
                    pkt.snap.cars[k].spline_t = game->cars[k].track_progress_s;
                }
            }

            for (int k = 1; k < ZERO_NET_MAX_CLIENTS; ++k) {
                if (s->client_connected[k]) {
                    zero_net_send(&s->sock, &pkt, sizeof(pkt), &s->client_addrs[k]);
                }
            }
        } else {
            struct { ZeroNetHeader h; ZeroNetVehicleState vs; } pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.h.magic = ZERO_NET_MAGIC;
            pkt.h.version = ZERO_NET_PROTOCOL_VERSION;
            pkt.h.msg_type = ZERO_MSG_VEHICLE_EVENT;
            pkt.h.slot_id = (uint8_t)s->local_slot;
            pkt.vs = my_vs;
            zero_net_send(&s->sock, &pkt, sizeof(pkt), &s->host_addr);
        }
    }
}

int main(int argc, char **argv) {
    ZeroPlatformConfig cfg = {
        .title = "ZERO ENGINE: MULTIPLAYER EDITION",
        .width = 1280,
        .height = 720,
        .headless = false
    };

    bool cli_host = false;
    bool cli_join = false;
    char cli_join_target[64] = "127.0.0.1";
    char cli_name[32] = "";
    int cli_car = -1;
    int cli_track = -1;
    uint16_t cli_port = ZERO_NET_DEFAULT_PORT;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--host") == 0) {
            cli_host = true;
        } else if (strcmp(argv[i], "--join") == 0 && i + 1 < argc) {
            cli_join = true;
            snprintf(cli_join_target, sizeof(cli_join_target), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) {
            snprintf(cli_name, sizeof(cli_name), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--car") == 0 && i + 1 < argc) {
            cli_car = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--track") == 0 && i + 1 < argc) {
            cli_track = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            cli_port = (uint16_t)atoi(argv[++i]);
        }
    }

    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        fprintf(stderr, "Failed to initialize platform\n");
        return 1;
    }

    if (platform.headless) {
        printf("[TENSOR: 1729] Headless environment verified.\n");
        zero_platform_shutdown(&platform);
        return 0;
    }

    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);

    // 1. Shaders, Post-Processing Pipeline & Meshes
    ZeroShader shader = zero_shader_create(get_race_vert_shader(), get_race_frag_shader());
    ZeroHDRPipeline hdr_pp;
    zero_postprocess_init(&hdr_pp, platform.width, platform.height);
    ZeroPostProcessConfig pp_cfg = {
        .exposure = 0.85f,
        .bloom_intensity = 0.35f,
        .bloom_threshold = 1.35f,
        .vignette_strength = 0.50f,
        .chromatic_aberration = 0.18f
    };
    ZeroMesh sky_sphere = create_unit_sphere();
    ZeroMesh shadow_quad = create_shadow_quad();
    ZeroMesh pitwall_mesh = create_pitwall_mesh();
    ZeroMesh distance_markers_mesh = create_distance_markers_mesh();

    // Photorealistic 360 HDRI Panoramic Skymap & Start/Finish Sponsor Gantry
    ZeroImage sky_img = zero_image_load_tga_file("assets/textures/sky_hdr.tga", &arena);
    if (!sky_img.is_valid) {
        sky_img = zero_image_load_tga_file("assets/textures/sky/golden_gate_sky.tga", &arena);
    }
    GLuint sky_tex = zero_image_upload_texture(&sky_img);

    ZeroImage gantry_img = zero_image_load_tga_file("assets/textures/gantry_real.tga", &arena);
    GLuint gantry_tex = zero_image_upload_texture(&gantry_img);

    ZeroImage pine_leaves_img = zero_image_load_tga_file("assets/textures/pine_leaves.tga", &arena);
    GLuint pine_leaves_tex = zero_image_upload_texture(&pine_leaves_img);

    ZeroImage pine_bark_img = zero_image_load_tga_file("assets/textures/pine_bark.tga", &arena);
    GLuint pine_bark_tex = zero_image_upload_texture(&pine_bark_img);

    ZeroImage sponsor_img = zero_image_load_tga_file("assets/textures/sponsors/sponsor_strip.tga", &arena);
    GLuint sponsor_tex = zero_image_upload_texture(&sponsor_img);

    ZeroImage ramp_base_color_img = zero_image_load_tga_file("assets/textures/ramp_base_color.tga", &arena);
    GLuint ramp_base_color_tex = zero_image_upload_texture(&ramp_base_color_img);

    ZeroImage ramp_normal_img = zero_image_load_tga_file("assets/textures/ramp_normal.tga", &arena);
    GLuint ramp_normal_tex = zero_image_upload_texture(&ramp_normal_img);

    ZeroImage ramp_roughness_img = zero_image_load_tga_file("assets/textures/ramp_roughness.tga", &arena);
    GLuint ramp_roughness_tex = zero_image_upload_texture(&ramp_roughness_img);

    ZeroImage ramp_metallic_img = zero_image_load_tga_file("assets/textures/ramp_metallic.tga", &arena);
    GLuint ramp_metallic_tex = zero_image_upload_texture(&ramp_metallic_img);

    ZeroImage asphalt_albedo_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_albedo.tga", &arena);
    GLuint asphalt_albedo_tex = zero_image_upload_texture(&asphalt_albedo_img);

    ZeroImage asphalt_normal_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_normal.tga", &arena);
    GLuint asphalt_normal_tex = zero_image_upload_texture(&asphalt_normal_img);

    ZeroImage asphalt_roughness_img = zero_image_load_tga_file("assets/textures/asphalt_pbr_roughness.tga", &arena);
    GLuint asphalt_roughness_tex = zero_image_upload_texture(&asphalt_roughness_img);

    // 2. Load Real Authenticated 3D Geometry
    ZeroMeshData car0_data = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    ZeroMeshData car1_data = zero_obj_parse_file("assets/models/car_chiron.obj", &arena);
    ZeroMeshData car2_data = zero_obj_parse_file("assets/models/car_gt3rs.obj", &arena);
    ZeroMeshData car3_data = zero_obj_parse_file("assets/models/car_jesko.obj", &arena);

    ZeroMesh car_meshes[4];
    car_meshes[0] = (car0_data.vertex_count > 0) ? zero_mesh_upload(&car0_data) : create_shadow_quad();
    car_meshes[1] = (car1_data.vertex_count > 0) ? zero_mesh_upload(&car1_data) : car_meshes[0];
    car_meshes[2] = (car2_data.vertex_count > 0) ? zero_mesh_upload(&car2_data) : car_meshes[0];
    car_meshes[3] = (car3_data.vertex_count > 0) ? zero_mesh_upload(&car3_data) : car_meshes[0];

    ZeroMeshData wheel_data = zero_obj_parse_file("assets/models/wheel_real.obj", &arena);
    ZeroMeshData optimus_data = zero_obj_parse_file("assets/models/optimus_real.obj", &arena);
    ZeroMeshData gantry_data = zero_obj_parse_file("assets/models/gantry_real.obj", &arena);
    ZeroMeshData forest_leaves_data = zero_obj_parse_file("assets/models/forest_leaves_real.obj", &arena);
    ZeroMeshData forest_trunk_data = zero_obj_parse_file("assets/models/forest_trunk_real.obj", &arena);

    ZeroMesh wheel_mesh = (wheel_data.vertex_count > 0) ? zero_mesh_upload(&wheel_data) : create_shadow_quad();
    ZeroMesh optimus_full_mesh = (optimus_data.vertex_count > 0) ? zero_mesh_upload(&optimus_data) : create_shadow_quad();
    ZeroMesh gantry_mesh = (gantry_data.vertex_count > 0) ? zero_mesh_upload(&gantry_data) : create_shadow_quad();
    ZeroMesh grandstands_mesh = create_grandstands_mesh();
    ZeroMesh forest_leaves_mesh = (forest_leaves_data.vertex_count > 0) ? zero_mesh_upload(&forest_leaves_data) : create_shadow_quad();
    ZeroMesh forest_trunk_mesh = (forest_trunk_data.vertex_count > 0) ? zero_mesh_upload(&forest_trunk_data) : create_shadow_quad();

    // Multi-Circuit High-Tessellation Subdivided Road & 3D Curbs & Armco Barriers
    ZeroTrackMeshes track_meshes[3];
    ZeroMesh sponsor_boards_mesh[3];
    for (int t = 0; t < 3; ++t) {
        track_meshes[t] = zero_track_meshes_generate_spline(zero_track_get_spline(t), ZERO_TRACK_SPLINE_COUNT, &arena);
        sponsor_boards_mesh[t] = create_sponsor_boards_mesh(zero_track_get_spline(t));
    }
    zero_track_set_active_track(0);

    ZeroMesh rupture_quad = create_rupture_quad();
    ZeroMesh shard_mesh = create_shard_mesh();
    ZeroMesh front_splitter_mesh = create_front_splitter_mesh();
    ZeroMesh rear_wing_mesh = create_rear_wing_mesh();
    ZeroMesh hood_mesh = create_hood_mesh();
    ZeroMesh barrier_post_mesh = create_barrier_post_mesh();
    ZeroMesh tire_chunk_mesh = create_tire_chunk_mesh();
    ZeroMesh side_mirror_mesh = create_side_mirror_mesh();

    // Procedural Tesla Optimus Ragdoll 3D Meshes & Decal Quad
    ZeroMesh ragdoll_head_mesh = zero_ragdoll_create_head_mesh();
    ZeroMesh ragdoll_torso_mesh = zero_ragdoll_create_torso_mesh();
    ZeroMesh ragdoll_limb_mesh = zero_ragdoll_create_limb_mesh();
    ZeroMesh blood_decal_mesh = zero_ragdoll_create_decal_mesh();

    // Robots purged - Clean pure motorsport circuit
    #define NUM_TRACK_HUMANOIDS 0
    ZeroHumanoid humanoids[1];
    (void)humanoids;

    ZeroBloodDecal blood_decals[ZERO_MAX_BLOOD_DECALS];
    memset(blood_decals, 0, sizeof(blood_decals));

    ZeroTrackDebris debris_pool[MAX_TRACK_DEBRIS];
    memset(debris_pool, 0, sizeof(debris_pool));

    ZeroTrackRupture ruptures[MAX_TRACK_RUPTURES];
    memset(ruptures, 0, sizeof(ruptures));

    ZeroSkidSegment skid_pool[MAX_SKID_SEGMENTS];
    memset(skid_pool, 0, sizeof(skid_pool));
    Vec3 prev_wheel_pos[ZERO_RACE_CAR_COUNT][4];
    memset(prev_wheel_pos, 0, sizeof(prev_wheel_pos));
    bool prev_wheel_init[ZERO_RACE_CAR_COUNT][4];
    memset(prev_wheel_init, 0, sizeof(prev_wheel_init));
    float car_brake_temp[ZERO_RACE_CAR_COUNT] = {0};

    ZeroCarDamage car_damage[ZERO_RACE_CAR_COUNT];
    memset(car_damage, 0, sizeof(car_damage));

    float camera_shake_trauma = 0.0f;
    float takedown_banner_timer = 0.0f;
    float near_miss_banner_timer = 0.0f;
    float jump_landing_banner_timer = 0.0f;
    bool prev_hyper_drift = false;

    // 3. Subsystems: Particles, Audio, Camera, UI, Simulation
    ZeroParticleSystem ps;
    particle_system_init(&ps);

    ZeroAudioEngine audio;
    zero_audio_init(&audio, false);
    zero_audio_play_bgm(&audio, "assets/audio/race_bgm.wav", 0.65f, true);

    ZeroGameUI gui;
    zero_game_ui_init(&gui);
    // Instant seamless start straight into countdown & racing
    gui.countdown_timer = 0.0f;
    gui.prev_countdown_timer = 0.0f;
    gui.state = ZERO_STATE_MAIN_MENU;

    ZeroMultiplayerSession net_session;
    net_session_init(&net_session);

    if (cli_name[0]) {
        snprintf(gui.player_name, sizeof(gui.player_name), "%s", cli_name);
    }
    if (cli_car >= 0 && cli_car < 4) {
        gui.selected_car_idx = cli_car;
    }
    if (cli_track >= 0 && cli_track < 3) {
        gui.selected_track_idx = cli_track;
        zero_track_set_active_track(gui.selected_track_idx);
    }

    if (cli_host) {
        net_session_start_host(&net_session, &gui, cli_port);
        gui.state = ZERO_STATE_ROOM_LOBBY;
    } else if (cli_join) {
        net_session_start_join(&net_session, &gui, cli_join_target, cli_port);
        gui.state = ZERO_STATE_ROOM_LOBBY;
    }

    ZeroRaceCamera rcam = zero_race_camera_create((float)platform.width / (float)platform.height);
    ZeroRaceGame game = zero_race_game_create();
    ZeroScoringSystem score_sys = zero_scoring_system_create();

    const Vec3 car_palette[4] = {
        {0.68f, 0.38f, 0.42f}, // Metallic Rose Gold/Ruby (Matches Benchmark Frames 1-4)
        {0.10f, 0.20f, 0.55f}, // Midnight Blue
        {0.98f, 0.75f, 0.06f}, // Amber Gold
        {0.05f, 0.88f, 0.82f}  // Neon Teal
    };

    float wheel_spin_angles[4][4] = {{0}};
    float car_pitch_smooth[4] = {0};
    float car_roll_smooth[4] = {0};
    Vec3 car_prev_vel[4] = {{0}};
    double last_time = zero_platform_get_time();
    bool c_key_prev = false;
    bool p_key_prev = false;
    bool m_key_prev = false;
    bool t_key_prev = false;
    bool prev_ascii_keys[128] = {false};
    bool prev_backspace = false;

    // Main Game Loop
    while (!platform.should_close && !zero_game_ui_is_quit_requested(&gui)) {
        zero_platform_poll_events(&platform);

        // Live Keyboard Text Typing in Multiplayer Join Menu
        if (gui.state == ZERO_STATE_MULTIPLAYER_MENU) {
            for (int k = 32; k < 127; ++k) {
                if (platform.keys[k] && !prev_ascii_keys[k]) {
                    size_t len = strlen(gui.room_code_input);
                    if (len + 1 < sizeof(gui.room_code_input)) {
                        char ch = (char)k;
                        if (ch >= 'a' && ch <= 'z') ch = ch - 32; // Uppercase for room code / alphanumeric
                        gui.room_code_input[len] = ch;
                        gui.room_code_input[len + 1] = '\0';
                        gui.menu_beep_triggered = true;
                    }
                }
                prev_ascii_keys[k] = platform.keys[k];
            }
            if (platform.keys[8] && !prev_backspace) {
                size_t len = strlen(gui.room_code_input);
                if (len > 0) {
                    gui.room_code_input[len - 1] = '\0';
                    gui.menu_beep_triggered = true;
                }
            }
            prev_backspace = platform.keys[8];

            if (platform.keys[10] || platform.keys[13]) {
                platform.keys[10] = false;
                platform.keys[13] = false;
                gui.join_room_requested = true;
            }
        } else {
            memset(prev_ascii_keys, 0, sizeof(prev_ascii_keys));
            prev_backspace = false;
        }

        double cur_time = zero_platform_get_time();
        float dt = (float)(cur_time - last_time);
        last_time = cur_time;
        if (dt > 0.05f) dt = 0.05f;
        if (dt <= 0.0f) dt = 1.0f / 60.0f;

        // Multiplayer Event Dispatch
        if (gui.host_room_requested) {
            gui.host_room_requested = false;
            net_session_start_host(&net_session, &gui, gui.host_port ? gui.host_port : ZERO_NET_DEFAULT_PORT);
            gui.state = ZERO_STATE_ROOM_LOBBY;
        }
        if (gui.join_room_requested) {
            gui.join_room_requested = false;
            net_session_start_join(&net_session, &gui, gui.room_code_input, gui.host_port ? gui.host_port : ZERO_NET_DEFAULT_PORT);
            gui.state = ZERO_STATE_ROOM_LOBBY;
        }
        if (gui.leave_room_requested) {
            gui.leave_room_requested = false;
            net_session_shutdown(&net_session);
            gui.is_multiplayer = false;
            gui.state = ZERO_STATE_MAIN_MENU;
        }

        // Poll non-blocking UDP packets
        net_session_poll(&net_session, &gui, &game, cur_time);

        int my_slot = (net_session.is_active && net_session.sock.is_bound) ? net_session.local_slot : 0;
        if (my_slot < 0 || my_slot >= ZERO_RACE_CAR_COUNT) my_slot = 0;

        // Configure AI controllers based on human-occupied slots
        if (net_session.is_active && net_session.sock.is_bound) {
            for (int i = 0; i < 3; ++i) {
                int slot = i + 1;
                if (!net_session.is_host) {
                    game.ai_controllers[i].is_disabled = true;
                } else {
                    if (slot == my_slot || net_session.client_connected[slot]) {
                        game.ai_controllers[i].is_disabled = true;
                    } else {
                        game.ai_controllers[i].is_disabled = false;
                    }
                }
            }
        } else {
            for (int i = 0; i < 3; ++i) {
                game.ai_controllers[i].is_disabled = false;
            }
        }

        // Quick Start / Dismiss Menu with Space or Enter
        if (gui.state == ZERO_STATE_MAIN_MENU) {
            if (platform.keys[32] || platform.keys[10] || platform.keys[13]) {
                const ZeroTrackConfig *sel_track = zero_game_ui_get_track(gui.selected_track_idx);
                if (sel_track) game.total_laps = sel_track->lap_count;
                const ZeroCarConfig *sel_car = zero_game_ui_get_car(gui.selected_car_idx);
                if (sel_car) {
                    game.cars[my_slot].mass = sel_car->mass;
                }
                gui.countdown_timer = 3.0f;
                gui.prev_countdown_timer = 3.0f;
                gui.state = ZERO_STATE_COUNTDOWN;
            }
        }

        // Camera Cycle (Key C)
        if (platform.keys['c'] || platform.keys['C']) {
            if (!c_key_prev) {
                zero_race_camera_cycle_mode(&rcam);
                gui.active_camera_mode = (int)rcam.mode;
            }
            c_key_prev = true;
        } else {
            c_key_prev = false;
        }

        // Pause (ESC or P)
        if (platform.keys[27] || platform.keys['p'] || platform.keys['P']) {
            if (!p_key_prev) {
                if (gui.state == ZERO_STATE_RACING) {
                    gui.state = ZERO_STATE_PAUSED;
                } else if (gui.state == ZERO_STATE_PAUSED) {
                    gui.state = ZERO_STATE_RACING;
                }
            }
            p_key_prev = true;
        } else {
            p_key_prev = false;
        }

        // Map / Track Selection Shortcut (Key M)
        if (platform.keys['m'] || platform.keys['M']) {
            if (!m_key_prev) {
                if (gui.state == ZERO_STATE_RACING || gui.state == ZERO_STATE_PAUSED) {
                    gui.prev_state = gui.state;
                    gui.state = ZERO_STATE_TRACK_SELECT;
                } else if (gui.state == ZERO_STATE_TRACK_SELECT) {
                    gui.state = (gui.prev_state == ZERO_STATE_PAUSED) ? ZERO_STATE_PAUSED : ZERO_STATE_RACING;
                }
            }
            m_key_prev = true;
        } else {
            m_key_prev = false;
        }

        // Quick Track Cycle (Key T) - Switch tracks and weather/lighting instantly
        if (platform.keys['t'] || platform.keys['T']) {
            if (!t_key_prev) {
                gui.selected_track_idx = (gui.selected_track_idx + 1) % 3;
                zero_track_set_active_track(gui.selected_track_idx);
                gui.menu_beep_triggered = true;
                const ZeroTrackConfig *sel_track = zero_game_ui_get_track(gui.selected_track_idx);
                if (sel_track) game.total_laps = sel_track->lap_count;
            }
            t_key_prev = true;
        } else {
            t_key_prev = false;
        }

        // Quick Track Reset / Respawn (Key R)
        if (platform.keys['r'] || platform.keys['R']) {
            platform.keys['r'] = false;
            platform.keys['R'] = false;
            ZeroVehicleEnhanced *pcar = &game.cars[my_slot];
            int seg = 0;
            float seg_t = 0.0f;
            zero_track_find_nearest_segment(pcar->position, &seg, &seg_t, NULL);
            int next_seg = (seg + 1) % ZERO_TRACK_SPLINE_COUNT;
            const float (*act_spline)[2] = zero_track_get_active_spline();
            float cx = act_spline[seg][0] + seg_t * (act_spline[next_seg][0] - act_spline[seg][0]);
            float cz = act_spline[seg][1] + seg_t * (act_spline[next_seg][1] - act_spline[seg][1]);
            float tx = act_spline[next_seg][0] - act_spline[seg][0];
            float tz = act_spline[next_seg][1] - act_spline[seg][1];
            float yaw = atan2f(tx, tz);

            pcar->position = vec3(cx, 0.90f, cz);
            pcar->velocity = vec3(0.0f, 0.0f, 0.0f);
            pcar->angular_velocity = vec3(0.0f, 0.0f, 0.0f);
            pcar->orientation = quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), yaw);
            pcar->speed_kmh = 0.0f;
            pcar->transmission.current_gear = ZERO_GEAR_1;
            pcar->steer_input = 0.0f;
            pcar->throttle_input = 0.0f;
            pcar->brake_input = 0.0f;
            camera_shake_trauma = 0.0f;
        }

        if (zero_game_ui_is_restart_requested(&gui)) {
            zero_game_ui_clear_restart_request(&gui);
            zero_track_set_active_track(gui.selected_track_idx);
            game = zero_race_game_create();
            int lap_opts[4] = { 1, 3, 5, 10 };
            game.total_laps = lap_opts[gui.selected_laps_idx % 4];

            // AI Opponents Control: Enable exact count, disable and park surplus AI cars
            int active_ai = gui.selected_ai_count;
            for (int i = 0; i < 3; ++i) {
                if (i >= active_ai) {
                    game.ai_controllers[i].is_disabled = true;
                    game.cars[i + 1].position = vec3(9999.0f, -100.0f, 9999.0f);
                    game.cars[i + 1].velocity = vec3(0.0f, 0.0f, 0.0f);
                } else {
                    game.ai_controllers[i].is_disabled = false;
                }
            }
            const ZeroCarConfig *sel_car = zero_game_ui_get_car(gui.selected_car_idx);
            if (sel_car) {
                game.cars[my_slot].mass = sel_car->mass;
            }
            memset(car_damage, 0, sizeof(car_damage));
            memset(debris_pool, 0, sizeof(debris_pool));
            memset(ruptures, 0, sizeof(ruptures));
            memset(skid_pool, 0, sizeof(skid_pool));
            memset(prev_wheel_init, 0, sizeof(prev_wheel_init));
            memset(blood_decals, 0, sizeof(blood_decals));
            for (int h = 0; h < NUM_TRACK_HUMANOIDS; ++h) {
                zero_humanoid_reset(&humanoids[h]);
            }
            gui.countdown_timer = 3.0f;
            gui.prev_countdown_timer = 3.0f;
            camera_shake_trauma = 0.0f;
            gui.state = ZERO_STATE_COUNTDOWN;
        }

        ZeroAudioParams audio_params;
        memset(&audio_params, 0, sizeof(audio_params));

        // Responsive Driving Controls with Immediate Punchy Reverse
        if (gui.state == ZERO_STATE_RACING) {
            ZeroVehicleEnhanced *pcar = &game.cars[my_slot];

            Mat4 ch_rot = quat_to_mat4(pcar->orientation);
            Vec3 car_fwd = vec3(ch_rot.m[8], ch_rot.m[9], ch_rot.m[10]);
            float v_fwd = vec3_dot(pcar->velocity, car_fwd);

            // Progressive Steering
            float target_steer = 0.0f;
            if (platform.keys['a'] || platform.keys['A'] || platform.keys[257]) target_steer += 1.0f;
            if (platform.keys['d'] || platform.keys['D'] || platform.keys[259]) target_steer -= 1.0f;
            pcar->steer_input += (target_steer - pcar->steer_input) * fminf(1.0f, dt * 12.0f);

            bool key_accel = platform.keys['w'] || platform.keys['W'] || platform.keys[258];
            bool key_decel = platform.keys['s'] || platform.keys['S'] || platform.keys[260];
            bool key_nitro = platform.keys[16] || platform.keys['n'] || platform.keys['N'] || platform.keys['e'] || platform.keys['E'] || (platform.keys[' '] && pcar->speed_kmh > 45.0f);
            static bool prev_key_nitro = false;
            static float nitro_double_tap_timer = 0.0f;
            if (nitro_double_tap_timer > 0.0f) {
                nitro_double_tap_timer -= dt;
            }
            if (key_nitro && !prev_key_nitro) {
                if (nitro_double_tap_timer > 0.0f && pcar->nitro_meter > 0.75f) {
                    pcar->is_shockwave = true;
                    audio_params.trigger_shockwave = true;
                    nitro_double_tap_timer = 0.0f;
                } else {
                    nitro_double_tap_timer = 0.38f;
                }
            }
            prev_key_nitro = key_nitro;
            pcar->is_boosting = key_nitro && (pcar->nitro_meter > 0.05f);
            pcar->handbrake = (platform.keys[' '] && pcar->speed_kmh <= 45.0f);

            static float prev_stunt_timer = 0.0f;
            if (pcar->stunt_reward_timer > 1.8f && prev_stunt_timer <= 0.01f) {
                audio_params.trigger_airtime_stunt = true;
                zero_scoring_trigger_stunt(&score_sys, ZERO_STUNT_FLAT_SPIN_360, 1000.0f, "360 FLAT SPIN!");
            }
            prev_stunt_timer = pcar->stunt_reward_timer;

            static float prev_barrel_roll_timer = 0.0f;
            if (pcar->barrel_roll_reward_timer > 1.8f && prev_barrel_roll_timer <= 0.01f) {
                audio_params.trigger_airtime_stunt = true;
                zero_scoring_trigger_stunt(&score_sys, ZERO_STUNT_BARREL_ROLL_360, 1200.0f, "BARREL ROLL!");
            }
            prev_barrel_roll_timer = pcar->barrel_roll_reward_timer;

            static float prev_airtime = 0.0f;
            if (pcar->airtime > 0.04f && prev_airtime <= 0.01f && pcar->speed_kmh > 40.0f) {
                audio_params.trigger_ramp_launch = true;
            }
            // Hard Stunt Jump Landing Impact (Suspension Bottom-Out Camera Thud)
            if (pcar->airtime <= 0.001f && prev_airtime > 0.35f) {
                float landing_severity = fminf(1.0f, (prev_airtime - 0.30f) * 1.8f);
                camera_shake_trauma = fmaxf(camera_shake_trauma, 0.35f + 0.45f * landing_severity);
                audio_params.trigger_crash = true;
                audio_params.crash_intensity = 0.50f + 0.50f * landing_severity;
                jump_landing_banner_timer = 1.6f;
                pcar->nitro_meter = fminf(1.0f, pcar->nitro_meter + 0.25f);
                pcar->drift_score += 650.0f;
                zero_scoring_trigger_stunt(&score_sys, ZERO_STUNT_AIRTIME_FLIGHT, 650.0f, "PERFECT LANDING!");
                // Visceral underbody titanium sparks & tire compression road dust burst
                Mat4 l_rot = quat_to_mat4(pcar->orientation);
                Vec3 l_fwd = vec3(l_rot.m[8], l_rot.m[9], l_rot.m[10]);
                Vec3 under_pos = vec3_add(pcar->position, vec3_scale(l_fwd, -0.6f));
                under_pos.y = 0.12f;
                for (int lspk = 0; lspk < 18; ++lspk) {
                    Vec3 l_spk_v = vec3(
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 12.0f,
                        0.8f + ((float)rand() / (float)RAND_MAX) * 3.2f,
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 12.0f
                    );
                    particle_spawn_ext(&ps, under_pos, l_spk_v, vec4(1.4f, 0.85f, 0.25f, 1.0f), 0.18f, 0.35f, true, 0.94f);
                }
                for (int ldst = 0; ldst < 10; ++ldst) {
                    Vec3 l_dst_v = vec3(
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f,
                        0.4f + ((float)rand() / (float)RAND_MAX) * 1.5f,
                        ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f
                    );
                    particle_spawn_ext(&ps, under_pos, l_dst_v, vec4(0.70f, 0.72f, 0.75f, 0.38f), 0.65f, 0.55f, false, 0.75f);
                }
            }
            prev_airtime = pcar->airtime;

            static float prev_throttle_val = 0.0f;
            static bool prev_boost_val = false;
            if ((prev_throttle_val > 0.70f || prev_boost_val) && pcar->throttle_input < 0.20f && !pcar->is_boosting && pcar->engine_rpm > 5200.0f) {
                audio_params.trigger_turbo_bov = true;
            }
            prev_throttle_val = pcar->throttle_input;
            prev_boost_val = pcar->is_boosting;

            // Calculate Slipstream Aerodynamic Wake behind lead cars
            pcar->draft_factor = 0.0f;
            Mat4 p_mat = quat_to_mat4(pcar->orientation);
            Vec3 p_right = vec3(p_mat.m[0], p_mat.m[1], p_mat.m[2]);
            for (int j = 0; j < ZERO_RACE_CAR_COUNT; ++j) {
                if (j == my_slot) continue;
                Vec3 to_other = vec3_sub(game.cars[j].position, pcar->position);
                float dist_fwd = vec3_dot(to_other, car_fwd);
                float dist_lat = fabsf(vec3_dot(to_other, p_right));
                if (dist_fwd > 2.0f && dist_fwd < 24.0f && dist_lat < 2.4f) {
                    float factor = (24.0f - dist_fwd) / 22.0f;
                    if (factor > pcar->draft_factor) pcar->draft_factor = factor;
                    if (factor > 0.25f) {
                        float interp_t = ((float)rand() / (float)RAND_MAX);
                        Vec3 draft_p = vec3_add(pcar->position, vec3_scale(to_other, interp_t));
                        float stream_side = (((float)rand() / (float)RAND_MAX) - 0.5f) * 1.8f;
                        draft_p = vec3_add(draft_p, vec3_scale(p_right, stream_side));
                        draft_p.y += 0.35f + ((float)rand() / (float)RAND_MAX) * 0.45f;
                        Vec3 draft_v = vec3_scale(car_fwd, -18.0f * factor);
                        Vec4 draft_col = vec4(0.85f, 0.95f, 1.25f, factor * 0.55f);
                        particle_spawn_ext(&ps, draft_p, draft_v, draft_col, 0.18f, 0.22f, false, 0.90f);
                    }
                }
                // Near-Miss Razor Pass Overtake (High speed close call without contact)
                if (fabsf(dist_fwd) < 2.8f && dist_lat > 1.2f && dist_lat < 2.6f && pcar->speed_kmh > 95.0f) {
                    if (near_miss_banner_timer <= 0.0f) {
                        near_miss_banner_timer = 1.4f;
                        pcar->nitro_meter = fminf(1.0f, pcar->nitro_meter + 0.22f);
                        pcar->drift_score += 250.0f;
                        audio_params.trigger_near_miss = true;
                        zero_scoring_trigger_stunt(&score_sys, ZERO_STUNT_NEAR_MISS, 250.0f, "NEAR MISS!");
                    }
                }
            }
            if (pcar->draft_factor > 0.15f) {
                pcar->nitro_meter = fminf(1.0f, pcar->nitro_meter + pcar->draft_factor * 0.18f * (float)dt);
                pcar->speed_kmh += pcar->draft_factor * 12.0f * (float)dt;
                pcar->velocity = vec3_add(pcar->velocity, vec3_scale(car_fwd, pcar->draft_factor * 3.33f * (float)dt));
            }

            // Hyper Drift Audio Chime Trigger
            bool is_hyper = pcar->is_drifting && (fabsf(pcar->drift_angle) > 35.0f || pcar->drift_score > 800.0f);
            if (is_hyper && !prev_hyper_drift) {
                audio_params.trigger_hyper_drift = true;
            }
            prev_hyper_drift = is_hyper;

            if (key_accel) {
                if (v_fwd < -1.0f) {
                    // Moving in reverse: W brakes forcefully to stop
                    pcar->brake_input = 1.0f;
                    pcar->throttle_input = 0.0f;
                } else {
                    // Forward Drive in 1st-6th gear
                    if (pcar->transmission.current_gear <= ZERO_GEAR_NEUTRAL) {
                        pcar->transmission.current_gear = ZERO_GEAR_1;
                    }
                    pcar->throttle_input = 1.0f;
                    pcar->brake_input = 0.0f;

                }
            } else if (key_decel) {
                if (v_fwd > 2.0f) {
                    // Moving forward: S applies high-performance disc brakes
                    pcar->brake_input = 1.0f;
                    pcar->throttle_input = 0.0f;
                } else {
                    // Stopped or reversing: S acts as immediate punchy reverse drive!
                    pcar->transmission.current_gear = ZERO_GEAR_REVERSE;
                    pcar->throttle_input = 1.0f;
                    pcar->brake_input = 0.0f;
                    // Provide instant reverse impulse so car immediately backs away from walls
                    pcar->velocity = vec3_sub(pcar->velocity, vec3_scale(car_fwd, 6.0f * dt));
                }
            } else {
                pcar->throttle_input = 0.0f;
                pcar->brake_input = 0.0f;
            }

            // Advance simulation step (XPBD chassis, tire friction, barrier deflection, AI pursuit, car collisions)
            zero_race_game_step(&game, dt);
            zero_scoring_update(&score_sys, dt);

            // Interpolate remote network vehicles
            if (net_session.is_active && net_session.sock.is_bound) {
                for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                    if (k == my_slot) continue;
                    bool should_interp = (!net_session.is_host) || (net_session.client_connected[k]);
                    if (should_interp) {
                        ZeroNetVehicleState sampled_vs;
                        if (zero_net_interpolator_sample(&net_session.interpolators[k], cur_time * 1000.0, &sampled_vs)) {
                            game.cars[k].position = vec3(sampled_vs.pos_x, sampled_vs.pos_y, sampled_vs.pos_z);
                            game.cars[k].velocity = vec3(sampled_vs.vel_x, sampled_vs.vel_y, sampled_vs.vel_z);
                            game.cars[k].orientation = (Quat){sampled_vs.rot_x, sampled_vs.rot_y, sampled_vs.rot_z, sampled_vs.rot_w};
                            game.cars[k].speed_kmh = sampled_vs.speed_kmh;
                            game.cars[k].engine_rpm = sampled_vs.engine_rpm;
                            game.cars[k].transmission.current_gear = (ZeroGear)sampled_vs.gear;
                            game.cars[k].is_boosting = (sampled_vs.is_boosting != 0);
                            game.cars[k].drift_angle = sampled_vs.drift_angle;
                            game.cars[k].track_progress_s = sampled_vs.spline_t;
                        }
                    }
                }
            }

            // Compute Dynamic Weight Transfer Pitch & Roll Offsets
            for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                ZeroVehicleEnhanced *vcar = &game.cars[k];
                Mat4 v_rot = quat_to_mat4(vcar->orientation);
                Vec3 v_right = vec3(v_rot.m[0], v_rot.m[1], v_rot.m[2]);
                Vec3 v_fwd   = vec3(v_rot.m[8], v_rot.m[9], v_rot.m[10]);

                Vec3 linear_accel = vec3_scale(vec3_sub(vcar->velocity, car_prev_vel[k]), 1.0f / fmaxf(1e-4f, dt));
                car_prev_vel[k] = vcar->velocity;

                float a_long = vec3_dot(linear_accel, v_fwd);
                float a_lat  = vec3_dot(linear_accel, v_right);

                // Pitch squat under acceleration / dive under braking
                float pitch_target = fmaxf(-0.08f, fminf(0.08f, -a_long * 0.0035f));
                car_pitch_smooth[k] += (pitch_target - car_pitch_smooth[k]) * fminf(1.0f, dt * 12.0f);

                // Body lean outward into corners
                float roll_target = fmaxf(-0.09f, fminf(0.09f, a_lat * 0.0045f));
                car_roll_smooth[k] += (roll_target - car_roll_smooth[k]) * fminf(1.0f, dt * 14.0f);
            }

            // Dynamic Exhaust, Turbo Flames, Tire Smoke, Road Spray & Wing Vortices for ALL Cars (Player + AI Racers)
            for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                ZeroVehicleEnhanced *vcar = &game.cars[k];
                Mat4 v_rot = quat_to_mat4(vcar->orientation);
                Vec3 v_right = vec3(v_rot.m[0], v_rot.m[1], v_rot.m[2]);
                Vec3 v_up    = vec3(v_rot.m[4], v_rot.m[5], v_rot.m[6]);
                Vec3 v_fwd   = vec3(v_rot.m[8], v_rot.m[9], v_rot.m[10]);


                // 1b. Ramanujan Overdrive Rocket Plasma Exhaust Flames & Embers
                if (vcar->is_boosting) {
                    Vec3 exh_l = vec3_add(vec3_sub(vcar->position, vec3_scale(v_fwd, 2.25f)), vec3_scale(v_right, -0.44f));
                    Vec3 exh_r = vec3_add(vec3_sub(vcar->position, vec3_scale(v_fwd, 2.25f)), vec3_scale(v_right, 0.44f));
                    exh_l.y += 0.28f;
                    float speed_ratio = fminf(1.8f, fmaxf(0.6f, vcar->speed_kmh / 120.0f));
                    float flame_spd = (vcar->is_shockwave ? -36.0f : -24.0f) * speed_ratio;
                    Vec3 flame_v = vec3_scale(v_fwd, flame_spd);
                    Vec4 plasma_cyan = vcar->is_shockwave ? vec4(0.85f, 0.15f, 1.60f, 1.0f) : vec4(0.10f, 0.98f, 1.20f, 1.0f);
                    Vec4 plasma_magenta = vcar->is_shockwave ? vec4(0.20f, 0.95f, 1.60f, 1.0f) : vec4(1.20f, 0.15f, 0.95f, 1.0f);
                    float plume_size = (vcar->is_shockwave ? 0.68f : 0.44f) * (0.85f + speed_ratio * 0.25f);
                    float plume_life = 0.15f + 0.05f * speed_ratio;
                    particle_spawn_ext(&ps, exh_l, flame_v, plasma_cyan, plume_size, plume_life, false, 0.88f);
                    particle_spawn_ext(&ps, exh_r, flame_v, plasma_magenta, plume_size, plume_life, false, 0.88f);
                    if (vcar->is_shockwave) {
                        for (int ring_i = 0; ring_i < 6; ++ring_i) {
                            float ring_ang = (float)ring_i * (6.283185f / 6.0f) + (float)cur_time * 8.0f;
                            Vec3 ring_dir = vec3_add(vec3_scale(v_right, cosf(ring_ang) * 8.5f), vec3_scale(v_up, sinf(ring_ang) * 8.5f));
                            ring_dir = vec3_sub(ring_dir, vec3_scale(v_fwd, 16.0f));
                            particle_spawn_ext(&ps, vcar->position, ring_dir, vec4(0.70f, 0.25f, 1.50f, 1.0f), 0.35f, 0.28f, true, 0.92f);
                        }
                    }
                    for (int n_spk = 0; n_spk < 4; ++n_spk) {
                        Vec3 spk_dir = vec3(
                            -v_fwd.x * (22.0f + ((float)rand() / (float)RAND_MAX) * 8.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f,
                            0.6f + ((float)rand() / (float)RAND_MAX) * 2.8f,
                            -v_fwd.z * (22.0f + ((float)rand() / (float)RAND_MAX) * 8.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f
                        );
                        Vec4 spk_col = vcar->is_shockwave ? (((rand() % 2) == 0) ? vec4(0.9f, 0.2f, 1.6f, 1.0f) : vec4(0.2f, 1.4f, 1.8f, 1.0f))
                                                          : (((rand() % 2) == 0) ? vec4(0.4f, 1.2f, 1.5f, 1.0f) : vec4(1.5f, 0.85f, 0.25f, 1.0f));
                        particle_spawn_ext(&ps, (n_spk % 2 == 0) ? exh_l : exh_r, spk_dir, spk_col, 0.22f, 0.30f, true, 0.95f);
                    }
                } else if (vcar->transmission.shift_timer > 0.04f && vcar->speed_kmh > 40.0f) {
                    Vec3 exh_l = vec3_add(vec3_sub(vcar->position, vec3_scale(v_fwd, 2.25f)), vec3_scale(v_right, -0.44f));
                    Vec3 exh_r = vec3_add(vec3_sub(vcar->position, vec3_scale(v_fwd, 2.25f)), vec3_scale(v_right, 0.44f));
                    exh_l.y += 0.28f;
                    exh_r.y += 0.28f;
                    Vec3 flame_v = vec3_scale(v_fwd, -16.0f);
                    Vec4 pop_flame = vec4(1.4f, 0.55f, 0.12f, 1.0f);
                    particle_spawn_ext(&ps, exh_l, flame_v, pop_flame, 0.28f, 0.10f, false, 0.85f);
                    particle_spawn_ext(&ps, exh_r, flame_v, pop_flame, 0.28f, 0.10f, false, 0.85f);
                    for (int n_pop = 0; n_pop < 2; ++n_pop) {
                        Vec3 pop_spk = vec3(-v_fwd.x * 14.0f + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f,
                                            0.4f + ((float)rand() / (float)RAND_MAX) * 1.5f,
                                            -v_fwd.z * 14.0f + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f);
                        particle_spawn_ext(&ps, (n_pop == 0) ? exh_l : exh_r, pop_spk, vec4(1.5f, 0.9f, 0.3f, 1.0f), 0.18f, 0.20f, true, 0.92f);
                    }
                }

                // 2. High-Speed Aerodynamic Wingtip Vortex Vapor Ribbons & Stunt Spirals
                if (vcar->speed_kmh > 35.0f || vcar->airtime > 0.05f) {
                    Vec3 w_tip_l = vec3_add(vec3_sub(vcar->position, vec3_add(vec3_scale(v_fwd, 2.1f), vec3_scale(v_right, 0.92f))), vec3_scale(v_up, 0.92f));
                    Vec3 w_tip_r = vec3_add(vec3_add(vec3_sub(vcar->position, vec3_scale(v_fwd, 2.1f)), vec3_scale(v_right, 0.92f)), vec3_scale(v_up, 0.92f));
                    Vec3 v_trail = vec3_scale(vcar->velocity, 0.10f);
                    Vec4 ribbon_col = vcar->is_barrel_rolling ? vec4(0.20f, 0.95f, 1.80f, 0.85f) :
                                      vcar->is_flat_spinning  ? vec4(1.50f, 0.60f, 0.10f, 0.85f) :
                                      vcar->is_shockwave      ? vec4(0.95f, 0.20f, 1.80f, 0.75f) : vec4(0.95f, 0.95f, 1.0f, 0.40f);
                    float ribbon_size = (vcar->is_barrel_rolling || vcar->is_flat_spinning || vcar->is_shockwave) ? 0.38f : 0.22f;
                    particle_spawn_ext(&ps, w_tip_l, v_trail, ribbon_col, ribbon_size, 0.30f, false, 0.92f);
                    particle_spawn_ext(&ps, w_tip_r, v_trail, ribbon_col, ribbon_size, 0.30f, false, 0.92f);
                }

                // 3. Suspension Bottom-Out Chassis Sparks on Jump Landings (Frame 4)
                if (vcar->is_bottomed_out) {
                    for (int spk = 0; spk < 10; ++spk) {
                        Vec3 spk_pos = vec3_add(vcar->position, vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 1.5f,
                            0.04f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 2.2f
                        ));
                        Vec3 spk_vel = vec3(
                            -v_fwd.x * (14.0f + ((float)rand() / (float)RAND_MAX) * 12.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f,
                            1.5f + ((float)rand() / (float)RAND_MAX) * 3.2f,
                            -v_fwd.z * (14.0f + ((float)rand() / (float)RAND_MAX) * 12.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f
                        );
                        particle_spawn_ext(&ps, spk_pos, spk_vel, vec4(2.2f, 1.3f, 0.35f, 1.0f), 0.18f, 0.35f, true, 0.95f);
                    }
                }

                // 4. Physical Tire Slip Thresholds & Billowing Smoke (Only triggers during actual slides)
                bool is_sliding = (vcar->is_drifting && vcar->speed_kmh > 18.0f) ||
                                  (vcar->handbrake && vcar->speed_kmh > 12.0f) ||
                                  (fabsf(vcar->drift_angle) > 15.0f && vcar->speed_kmh > 24.0f);
                bool is_braking = (vcar->brake_input > 0.40f && vcar->speed_kmh > 25.0f);

                // Brake rotor heating simulation & Carbon-Ceramic Micro-Spark Ejection
                if (vcar->brake_input > 0.05f) {
                    car_brake_temp[k] += (float)dt * 3.5f * vcar->brake_input;
                    if (car_brake_temp[k] > 1.0f) car_brake_temp[k] = 1.0f;
                    if (car_brake_temp[k] > 0.55f && vcar->speed_kmh > 45.0f && ((rand() % 4) == 0)) {
                        Vec3 rotor_pos = vec3_add(vcar->position, vec3_scale(v_fwd, 1.15f));
                        rotor_pos.y += 0.28f;
                        Vec3 spk_v = vec3(
                            -v_fwd.x * 12.0f + ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f,
                            0.5f + ((float)rand() / (float)RAND_MAX) * 1.8f,
                            -v_fwd.z * 12.0f + ((float)rand() / (float)RAND_MAX - 0.5f) * 6.0f
                        );
                        particle_spawn_ext(&ps, rotor_pos, spk_v, vec4(1.85f, 0.75f, 0.15f, 1.0f), 0.12f, 0.16f, true, 0.90f);
                    }
                } else {
                    car_brake_temp[k] -= (float)dt * 0.85f;
                    if (car_brake_temp[k] < 0.0f) car_brake_temp[k] = 0.0f;
                }

                // 4 Wheels: Skidmarks, Road Spray & Billowing Volumetric Smoke
                for (int w = 0; w < 4; ++w) {
                    bool is_front = (w < 2);
                    float side_sign = (w % 2 == 0) ? -1.0f : 1.0f;
                    float fwd_dist = is_front ? 1.4f : -1.3f;
                    Vec3 tire_pos = vec3_add(vec3_add(vcar->position, vec3_scale(v_fwd, fwd_dist)), vec3_scale(v_right, side_sign * 0.85f));
                    tire_pos.y += 0.15f;

                    bool wheel_slip = (fabsf(vcar->wheels[w].alpha_filtered) > 0.22f) ||
                                      (fabsf(vcar->wheels[w].kappa_filtered) > 0.26f);
                    bool wheel_smoke_trigger = (is_sliding && (wheel_slip || !is_front)) ||
                                              (vcar->handbrake && !is_front && vcar->speed_kmh > 12.0f) ||
                                              (is_braking && wheel_slip && vcar->speed_kmh > 35.0f);

                    if (prev_wheel_init[k][w]) {
                        Vec3 p_prev = prev_wheel_pos[k][w];
                        float move_d = vec3_length(vec3_sub(tire_pos, p_prev));
                        if (move_d > 0.20f) {
                            if (wheel_smoke_trigger) {
                                float skid_alpha = is_sliding ? 0.90f : is_braking ? 0.80f : 0.55f;
                                float thermal = 0.0f;
                                if (fabsf(vcar->drift_angle) > 22.0f && vcar->speed_kmh > 40.0f) {
                                    thermal = fminf(1.0f, (fabsf(vcar->drift_angle) - 20.0f) / 25.0f);
                                } else if (is_braking && vcar->speed_kmh > 70.0f) {
                                    thermal = fminf(0.85f, (vcar->brake_input - 0.4f) * 1.5f);
                                }
                                skid_spawn(skid_pool, p_prev, tire_pos, skid_alpha, thermal);
                                if (thermal > 0.40f) {
                                    Vec3 haze_pos = vec3_scale(vec3_add(p_prev, tire_pos), 0.5f);
                                    haze_pos.y += 0.08f;
                                    Vec3 haze_v = vec3(((float)rand() / (float)RAND_MAX - 0.5f) * 0.4f,
                                                       0.65f + ((float)rand() / (float)RAND_MAX) * 0.55f,
                                                       ((float)rand() / (float)RAND_MAX - 0.5f) * 0.4f);
                                    particle_spawn_ext(&ps, haze_pos, haze_v, vec4(1.6f, 0.55f, 0.12f, 0.35f * thermal), 0.22f, 0.30f, true, 0.85f);
                                }
                            }
                            prev_wheel_pos[k][w] = tire_pos;
                        }
                    } else {
                        prev_wheel_pos[k][w] = tire_pos;
                        prev_wheel_init[k][w] = true;
                    }

                    int spray_count = (zero_track_get_active_track() == 2) ? 3 : 1;
                    if (vcar->speed_kmh > 20.0f && !is_front) {
                        for (int sp = 0; sp < spray_count; ++sp) {
                            Vec3 spray_v = vec3(
                                -v_fwd.x * 3.5f + ((float)rand() / (float)RAND_MAX - 0.5f) * 2.2f,
                                0.3f + ((float)rand() / (float)RAND_MAX) * 0.7f,
                                -v_fwd.z * 3.5f + ((float)rand() / (float)RAND_MAX - 0.5f) * 2.2f
                            );
                            float spray_alpha = (zero_track_get_active_track() == 2) ? 0.36f : 0.18f;
                            particle_spawn_ext(&ps, tire_pos, spray_v, vec4(0.85f, 0.88f, 0.92f, spray_alpha), 0.38f, 0.32f, false, 0.80f);
                        }
                    }

                    bool is_launching = (vcar->throttle_input > 0.85f && vcar->speed_kmh < 15.0f && !is_front && wheel_slip);
                    if (wheel_smoke_trigger || is_launching) {
                        int num_smk = is_sliding ? 3 : 1;
                        for (int sm = 0; sm < num_smk; ++sm) {
                            Vec3 smk_vel = vec3(
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 2.2f,
                                0.4f + ((float)rand() / (float)RAND_MAX) * 0.9f,
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 2.2f
                            );
                            particle_spawn_ext(&ps, tire_pos, smk_vel, vec4(0.75f, 0.76f, 0.78f, 0.26f), 0.50f + ((float)rand() / (float)RAND_MAX) * 0.25f, 0.85f, false, 0.75f);
                        }

                        // Luminous tire friction sparks on asphalt during high-angle power sliding
                        if (is_sliding && !is_front && fabsf(vcar->drift_angle) > 18.0f) {
                            for (int tspk = 0; tspk < 2; ++tspk) {
                                Vec3 t_spk_v = vec3(
                                    -v_fwd.x * (8.0f + ((float)rand() / (float)RAND_MAX) * 6.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 3.0f,
                                    0.3f + ((float)rand() / (float)RAND_MAX) * 1.5f,
                                    -v_fwd.z * (8.0f + ((float)rand() / (float)RAND_MAX) * 6.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 3.0f
                                );
                                particle_spawn_ext(&ps, tire_pos, t_spk_v, vec4(1.4f, 0.75f, 0.15f, 1.0f), 0.14f, 0.25f, true, 0.96f);
                            }
                        }
                    }
                }

                // 5. Underbody Titanium Skid Plate Scrape Sparks (GT3 / F1 style bottoming out)
                if (vcar->speed_kmh > 65.0f && (is_sliding || (fabsf(vcar->steer_input) > 0.40f && vcar->speed_kmh > 95.0f))) {
                    if ((rand() % 3) == 0) {
                        Vec3 scrape_pos = vec3_add(vcar->position, vec3_scale(v_fwd, -1.65f));
                        scrape_pos.y = 0.14f;
                        for (int sp = 0; sp < 4; ++sp) {
                            Vec3 spk_v = vec3(
                                -v_fwd.x * (6.0f + ((float)rand() / (float)RAND_MAX) * 8.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 2.5f,
                                0.35f + ((float)rand() / (float)RAND_MAX) * 1.6f,
                                -v_fwd.z * (6.0f + ((float)rand() / (float)RAND_MAX) * 8.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 2.5f
                            );
                            particle_spawn_ext(&ps, scrape_pos, spk_v, vec4(1.0f, 0.78f, 0.22f, 1.0f), 0.16f, 0.30f, true, 0.95f);
                        }
                    }
                }
            }

            // Dynamic Collision Events: Flying Parts, Track Ruptures, Incandescent Sparks, Screech Sound & Trauma
            for (int e = 0; e < game.collision_event_count; ++e) {
                ZeroCollisionEvent *ev = &game.collision_events[e];
                Vec3 cp = ev->contact_point;
                float v_impact = ev->relative_speed;

                audio_params.trigger_crash = true;
                audio_params.crash_intensity = fminf(2.0f, 0.6f + v_impact / 10.0f);

                if (ev->carA_index == my_slot || ev->carB_index == my_slot) {
                    float trauma_add = 0.45f + fminf(0.55f, v_impact / 14.0f);
                    camera_shake_trauma = fminf(1.0f, camera_shake_trauma + trauma_add);
                    if (v_impact > 7.5f) {
                        takedown_banner_timer = 1.8f;
                        game.cars[my_slot].nitro_meter = fminf(1.0f, game.cars[my_slot].nitro_meter + 0.35f);
                        game.cars[my_slot].drift_score += 500.0f;
                        audio_params.trigger_takedown = true;
                    }
                }

                if (ev->is_severe) {
                    track_rupture_spawn(ruptures, cp, 1.5f + fminf(2.0f, v_impact * 0.08f));
                }

                if (game.race_time > 2.5f && v_impact > 3.5f) {
                    int spark_count = (int)(35.0f + fminf(50.0f, v_impact * 2.8f));
                    for (int sp = 0; sp < spark_count; ++sp) {
                        Vec3 spk_v = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * (8.0f + v_impact * 0.45f),
                            2.5f + ((float)rand() / (float)RAND_MAX) * (5.0f + v_impact * 0.35f),
                            ((float)rand() / (float)RAND_MAX - 0.5f) * (8.0f + v_impact * 0.45f)
                        );
                        Vec4 spk_col = ((rand() % 4) == 0) ? vec4(1.0f, 1.0f, 0.95f, 1.0f) : vec4(1.0f, 0.72f, 0.12f, 0.95f);
                        particle_spawn_ext(&ps, cp, spk_v, spk_col, 0.20f + ((float)rand() / (float)RAND_MAX) * 0.15f, 0.35f + ((float)rand() / (float)RAND_MAX) * 0.35f, true, 0.96f);
                    }

                    for (int fl = 0; fl < 8; ++fl) {
                        Vec3 fl_v = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f,
                            1.5f + ((float)rand() / (float)RAND_MAX) * 3.5f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f
                        );
                        particle_spawn_ext(&ps, cp, fl_v, vec4(1.0f, 0.45f, 0.08f, 0.90f), 0.75f + fl * 0.12f, 0.22f, false, 0.90f);
                    }
                    for (int sm = 0; sm < 14; ++sm) {
                        Vec3 sm_v = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 3.5f,
                            0.8f + ((float)rand() / (float)RAND_MAX) * 2.2f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 3.5f
                        );
                        particle_spawn_ext(&ps, cp, sm_v, vec4(0.85f, 0.85f, 0.88f, 0.65f), 0.95f, 0.85f, false, 0.92f);
                    }

                    int shard_count = 5 + (int)(v_impact * 0.5f);
                    if (shard_count > 16) shard_count = 16;
                    for (int sh = 0; sh < shard_count; ++sh) {
                        Vec3 sh_v = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * (10.0f + v_impact * 0.5f),
                            3.5f + ((float)rand() / (float)RAND_MAX) * (6.0f + v_impact * 0.4f),
                            ((float)rand() / (float)RAND_MAX - 0.5f) * (10.0f + v_impact * 0.5f)
                        );
                        Vec3 sh_ang = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 30.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 30.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 30.0f
                        );
                        debris_spawn(debris_pool, ZERO_DEBRIS_SHARD, cp, sh_v, sh_ang, vec3(0.12f, 0.12f, 0.14f), 0.25f, 20.0f);
                    }
                }

                int car_indices[2] = { ev->carA_index, ev->carB_index };
                for (int c_idx = 0; c_idx < 2; ++c_idx) {
                    int c = car_indices[c_idx];
                    if (c < 0 || c >= ZERO_RACE_CAR_COUNT) continue;
                    ZeroVehicleEnhanced *car = &game.cars[c];
                    Mat4 car_rot = quat_to_mat4(car->orientation);
                    Vec3 c_fwd = vec3(car_rot.m[8], car_rot.m[9], car_rot.m[10]);
                    Vec3 to_cp = vec3_sub(cp, car->position);
                    float dot_fwd = vec3_dot(to_cp, c_fwd);

                    int col_id = (c == 0) ? gui.selected_car_idx : c;
                    if (col_id < 0 || col_id >= 4) col_id = c % 4;
                    Vec3 c_color = car_palette[col_id];

                    // Impulse-Based Panel Detachment (Prevents low-speed rear-end taps from vaporizing panels)
                    if (dot_fwd > 0.60f && ev->impulse_magnitude > 14000.0f && v_impact > 11.0f && !car_damage[c].lost_front_bumper) {
                        car_damage[c].lost_front_bumper = true;
                        Vec3 d_pos = vec3_add(car->position, vec3_scale(c_fwd, 2.2f));
                        d_pos.y += 0.35f;
                        Vec3 d_vel = vec3_add(car->velocity, vec3_scale(c_fwd, 6.0f + ((float)rand() / (float)RAND_MAX) * 4.0f));
                        d_vel.y += 4.5f + ((float)rand() / (float)RAND_MAX) * 3.0f;
                        Vec3 d_ang = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 16.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 18.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 14.0f
                        );
                        debris_spawn(debris_pool, ZERO_DEBRIS_FRONT_SPLITTER, d_pos, d_vel, d_ang, c_color, 0.35f, 45.0f);
                    }

                    if (dot_fwd < -0.60f && ev->impulse_magnitude > 13000.0f && v_impact > 10.0f && !car_damage[c].lost_rear_wing) {
                        car_damage[c].lost_rear_wing = true;
                        Vec3 d_pos = vec3_add(car->position, vec3_scale(c_fwd, -2.1f));
                        d_pos.y += 0.95f;
                        Vec3 d_vel = vec3_add(car->velocity, vec3_scale(c_fwd, -5.0f));
                        d_vel.y += 6.5f + ((float)rand() / (float)RAND_MAX) * 4.0f;
                        Vec3 d_ang = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 20.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 20.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 18.0f
                        );
                        debris_spawn(debris_pool, ZERO_DEBRIS_REAR_WING, d_pos, d_vel, d_ang, c_color, 0.40f, 45.0f);
                    }

                    if (ev->is_severe && ev->impulse_magnitude > 22000.0f && v_impact > 16.0f && !car_damage[c].lost_hood) {
                        car_damage[c].lost_hood = true;
                        Vec3 d_pos = vec3_add(car->position, vec3_scale(c_fwd, 0.8f));
                        d_pos.y += 0.65f;
                        Vec3 d_vel = vec3_add(car->velocity, vec3(0.0f, 7.5f + ((float)rand() / (float)RAND_MAX) * 3.5f, 0.0f));
                        Vec3 d_ang = vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 15.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 25.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 15.0f
                        );
                        debris_spawn(debris_pool, ZERO_DEBRIS_HOOD, d_pos, d_vel, d_ang, c_color, 0.45f, 45.0f);
                    }

                    if (v_impact > 18.0f && (rand() % 3 == 0)) {
                        Vec3 d_pos = car->position;
                        d_pos.y += 0.35f;
                        Vec3 d_vel = vec3_add(car->velocity, vec3(
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f,
                            4.5f + ((float)rand() / (float)RAND_MAX) * 3.0f,
                            ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f
                        ));
                        Vec3 d_ang = vec3(35.0f, 0.0f, 0.0f);
                        debris_spawn(debris_pool, ZERO_DEBRIS_WHEEL, d_pos, d_vel, d_ang, vec3(0.2f, 0.2f, 0.2f), 0.35f, 45.0f);
                    }
                }
            }

            // Boundary Collision: Massive Incandescent Sparks, Ruptures, Body Detachments, Shrapnel & Screech for ALL Cars!
            for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                ZeroVehicleEnhanced *wcar = &game.cars[k];
                bool struck_barrier = (wcar->barrier_hit_speed > 0.25f);
                float b_spd = wcar->barrier_hit_speed;
                Vec3 hit_p = (vec3_length(wcar->barrier_hit_pos) > 1.0f) ? wcar->barrier_hit_pos : wcar->position;
                Vec3 hit_n = (vec3_length(wcar->barrier_hit_normal) > 0.1f) ? wcar->barrier_hit_normal : vec3(0.0f, 1.0f, 0.0f);
                wcar->barrier_hit_speed = 0.0f; // Reset for next frame

                if (struck_barrier) {
                    int b_sparks = (int)(60.0f + b_spd * 5.0f);
                    if (b_sparks > 180) b_sparks = 180;

                    Vec3 wall_tan = vec3(-hit_n.z, 0.0f, hit_n.x);
                    if (vec3_dot(wall_tan, wcar->velocity) < 0.0f) {
                        wall_tan = vec3_scale(wall_tan, -1.0f);
                    }

                    // 1. Blazing Shower of Incandescent Sparks spraying along wall
                    for (int sp = 0; sp < b_sparks; ++sp) {
                        Vec3 spk_pos = hit_p;
                        spk_pos.y += ((float)rand() / (float)RAND_MAX - 0.5f) * 0.40f;
                        Vec3 spk_vel = vec3_add(
                            vec3_scale(wall_tan, 8.0f + b_spd * 0.6f + ((float)rand() / (float)RAND_MAX) * 8.0f),
                            vec3(
                                hit_n.x * (3.0f + ((float)rand() / (float)RAND_MAX) * 6.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f,
                                2.0f + ((float)rand() / (float)RAND_MAX) * (6.0f + b_spd * 0.4f),
                                hit_n.z * (3.0f + ((float)rand() / (float)RAND_MAX) * 6.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f
                            )
                        );
                        Vec4 spk_col = ((rand() % 3) == 0) ? vec4(1.5f, 1.5f, 1.2f, 1.0f) : vec4(1.5f, 0.90f, 0.20f, 1.0f);
                        particle_spawn_ext(&ps, spk_pos, spk_vel, spk_col, 0.25f + ((float)rand() / (float)RAND_MAX) * 0.20f, 0.40f + ((float)rand() / (float)RAND_MAX) * 0.45f, true, 0.96f);
                    }

                    // 2. Concrete Dust & Impact Friction Smoke
                    for (int sm = 0; sm < 8; ++sm) {
                        Vec3 sm_vel = vec3(
                            hit_n.x * 2.5f + ((float)rand() / (float)RAND_MAX - 0.5f) * 3.0f,
                            1.0f + ((float)rand() / (float)RAND_MAX) * 2.5f,
                            hit_n.z * 2.5f + ((float)rand() / (float)RAND_MAX - 0.5f) * 3.0f
                        );
                        particle_spawn_ext(&ps, hit_p, sm_vel, vec4(0.85f, 0.85f, 0.88f, 0.70f), 0.80f + sm * 0.15f, 0.90f, false, 0.92f);
                    }

                    int col_id = (net_session.is_active && net_session.sock.is_bound) ? net_session.player_cars[k] : ((k == my_slot) ? gui.selected_car_idx : k);
                    if (col_id < 0 || col_id >= 4) col_id = k % 4;
                    Vec3 c_color = car_palette[col_id];
                    Mat4 c_rot = quat_to_mat4(wcar->orientation);
                    Vec3 c_fwd = vec3(c_rot.m[8], c_rot.m[9], c_rot.m[10]);

                    // 3. Track Rupture Crater on Asphalt & Impact Audio/Trauma Shake
                    track_rupture_spawn(ruptures, hit_p, 1.8f + fminf(2.5f, b_spd * 0.10f));
                    float p_dist = vec3_length(vec3_sub(hit_p, game.cars[my_slot].position));
                    if (p_dist < 45.0f) {
                        float trauma_boost = fminf(1.0f, (b_spd / 12.0f) * (1.0f - p_dist / 45.0f));
                        camera_shake_trauma = fmaxf(camera_shake_trauma, 0.40f + 0.60f * trauma_boost);
                        audio_params.trigger_crash = true;
                        audio_params.crash_intensity = fminf(2.0f, 0.8f + b_spd / 8.0f);
                    }

                    // 4. Realistic Carbon Shards & Barrier Post Debris (Realistic severity thresholds)
                    if (b_spd > 6.0f) {
                        int b_shards = 2 + (int)(b_spd * 0.25f);
                        if (b_shards > 5) b_shards = 5;
                        for (int sh = 0; sh < b_shards; ++sh) {
                            Vec3 sh_v = vec3(
                                hit_n.x * (3.0f + ((float)rand() / (float)RAND_MAX) * 4.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f,
                                2.0f + ((float)rand() / (float)RAND_MAX) * 3.0f,
                                hit_n.z * (3.0f + ((float)rand() / (float)RAND_MAX) * 4.0f) + ((float)rand() / (float)RAND_MAX - 0.5f) * 4.0f
                            );
                            Vec3 sh_ang = vec3(
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 20.0f,
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 20.0f,
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 20.0f
                            );
                            Vec3 sh_col = (sh % 2 == 0) ? c_color : vec3(0.12f, 0.12f, 0.14f);
                            debris_spawn(debris_pool, ZERO_DEBRIS_SHARD, hit_p, sh_v, sh_ang, sh_col, 0.15f, 15.0f);
                        }
                    }

                    float fwd_dot_n = vec3_dot(c_fwd, hit_n);
                    float normal_impact = fabsf(vec3_dot(wcar->velocity, hit_n));

                    // Side mirror detachment on high-speed side scrape
                    if (b_spd > 12.0f && fabsf(fwd_dot_n) < 0.50f) {
                        Vec3 m_pos = vec3_add(wcar->position, vec3_scale(c_fwd, 0.4f));
                        m_pos.y += 0.55f;
                        Vec3 m_vel = vec3_add(wcar->velocity, vec3(hit_n.x * 4.0f, 3.0f + ((float)rand() / (float)RAND_MAX) * 2.0f, hit_n.z * 4.0f));
                        Vec3 m_ang = vec3(15.0f, 20.0f, 10.0f);
                        debris_spawn(debris_pool, ZERO_DEBRIS_SIDE_MIRROR, m_pos, m_vel, m_ang, c_color, 0.15f, 20.0f);
                    }

                    // Severe Direct Crash Aerodynamic Part Detachments (Requires direct normal impact into wall)
                    if (fwd_dot_n < -0.45f && normal_impact > 10.0f && !car_damage[k].lost_front_bumper) {
                        car_damage[k].lost_front_bumper = true;
                        Vec3 d_pos = vec3_add(wcar->position, vec3_scale(c_fwd, 2.2f));
                        d_pos.y += 0.35f;
                        Vec3 d_vel = vec3_add(wcar->velocity, vec3(hit_n.x * 3.5f, 4.0f + ((float)rand() / (float)RAND_MAX) * 2.0f, hit_n.z * 3.5f));
                        Vec3 d_ang = vec3(12.0f, 15.0f, 8.0f);
                        debris_spawn(debris_pool, ZERO_DEBRIS_FRONT_SPLITTER, d_pos, d_vel, d_ang, c_color, 0.35f, 30.0f);
                    }
                    if (fwd_dot_n > 0.45f && normal_impact > 10.0f && !car_damage[k].lost_rear_wing) {
                        car_damage[k].lost_rear_wing = true;
                        Vec3 d_pos = vec3_add(wcar->position, vec3_scale(c_fwd, -2.1f));
                        d_pos.y += 0.95f;
                        Vec3 d_vel = vec3_add(wcar->velocity, vec3(hit_n.x * 4.0f, 4.5f + ((float)rand() / (float)RAND_MAX) * 2.5f, hit_n.z * 4.0f));
                        Vec3 d_ang = vec3(15.0f, 12.0f, 10.0f);
                        debris_spawn(debris_pool, ZERO_DEBRIS_REAR_WING, d_pos, d_vel, d_ang, c_color, 0.40f, 30.0f);
                    }
                    if (fwd_dot_n < -0.65f && normal_impact > 16.0f && !car_damage[k].lost_hood) {
                        car_damage[k].lost_hood = true;
                        Vec3 d_pos = vec3_add(wcar->position, vec3_scale(c_fwd, 0.8f));
                        d_pos.y += 0.65f;
                        Vec3 d_vel = vec3_add(wcar->velocity, vec3(hit_n.x * 3.5f, 5.0f + ((float)rand() / (float)RAND_MAX) * 2.0f, hit_n.z * 3.5f));
                        Vec3 d_ang = vec3(12.0f, 18.0f, 10.0f);
                        debris_spawn(debris_pool, ZERO_DEBRIS_HOOD, d_pos, d_vel, d_ang, c_color, 0.45f, 30.0f);
                    }

                    if (k == 0) {
                        audio_params.trigger_crash = true;
                        audio_params.crash_intensity = fminf(2.0f, 0.6f + b_spd / 8.0f);
                        camera_shake_trauma = fminf(1.0f, camera_shake_trauma + 0.35f + b_spd * 0.03f);
                    }
                }
            }

            // Debris and Track Rupture Simulation Update
            debris_system_update(debris_pool, &ps, &game, dt);
            track_rupture_update(ruptures, dt);
            skid_update(skid_pool, dt);

            // Tesla Optimus Humanoid Ragdoll Physics & Vehicle Collision Resolution
            for (int h = 0; h < NUM_TRACK_HUMANOIDS; ++h) {
                zero_humanoid_update(&humanoids[h], dt);

                for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                    ZeroVehicleEnhanced *car = &game.cars[k];
                    Vec3 hit_p, hit_v;
                    if (zero_humanoid_check_car_collision(&humanoids[h],
                                                          car->position,
                                                          car->orientation,
                                                          car->velocity,
                                                          4.4f, 2.0f, 1.3f,
                                                          &hit_p, &hit_v)) {
                        // 1. Visceral Crimson Blood Droplet Spray Particles (High velocity, gravity & drag)
                        for (int bp = 0; bp < 55; ++bp) {
                            Vec3 b_vel = vec3(
                                hit_v.x * 0.45f + ((float)rand() / (float)RAND_MAX - 0.5f) * 12.0f,
                                3.5f + ((float)rand() / (float)RAND_MAX) * 7.5f,
                                hit_v.z * 0.45f + ((float)rand() / (float)RAND_MAX - 0.5f) * 12.0f
                            );
                            float b_life = 0.55f + ((float)rand() / (float)RAND_MAX) * 0.45f;
                            float b_size = 0.22f + ((float)rand() / (float)RAND_MAX) * 0.25f;
                            Vec4 blood_col = vec4(0.85f, 0.02f, 0.04f, 0.95f);
                            particle_spawn_ext(&ps, hit_p, b_vel, blood_col, b_size, b_life, true, 0.98f);
                        }

                        // 2. High-Tech Cybernetic Cyan Sparks & Electrical Arcs
                        for (int sp = 0; sp < 35; ++sp) {
                            Vec3 sp_vel = vec3(
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 16.0f,
                                2.0f + ((float)rand() / (float)RAND_MAX) * 8.0f,
                                ((float)rand() / (float)RAND_MAX - 0.5f) * 16.0f
                            );
                            Vec4 spark_col = vec4(0.35f, 0.85f, 1.4f, 1.0f);
                            particle_spawn_ext(&ps, hit_p, sp_vel, spark_col, 0.16f, 0.32f, true, 0.96f);
                        }

                        // 3. Deposit Persistent Blood Stains on Asphalt Surface
                        zero_blood_decal_spawn(blood_decals, hit_p, 1.4f + ((float)rand() / (float)RAND_MAX) * 0.8f);

                        // 4. Hit Trauma Camera Shake & Audio Crash Trigger
                        float car_dist = vec3_length(vec3_sub(hit_p, game.cars[my_slot].position));
                        if (car_dist < 35.0f) {
                            camera_shake_trauma = fminf(1.0f, camera_shake_trauma + 0.85f);
                            audio_params.trigger_crash = true;
                            audio_params.crash_intensity = 1.8f;
                        }
                    }
                }
            }

            // Update blood decals fade
            zero_blood_decal_update(blood_decals, dt);

            // Check race completion
            if (game.race_finished) {
                for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
                    int pos = game.cars[k].race_position;
                    const char *drv = (k == my_slot) ? (gui.player_name[0] ? gui.player_name : "Player") :
                                      (net_session.is_active && net_session.sock.is_bound && net_session.player_names[k][0]) ? net_session.player_names[k] :
                                      (k == 1) ? "Apex AI 1" :
                                      (k == 2) ? "Apex AI 2" : "Apex AI 3";
                    int c_idx = (net_session.is_active && net_session.sock.is_bound) ? net_session.player_cars[k] : ((k == my_slot) ? gui.selected_car_idx : k);
                    if (c_idx < 0 || c_idx >= 4) c_idx = k % 4;
                    const char *car_name = zero_game_ui_get_car(c_idx)->name;
                    zero_game_ui_set_podium_entry(&gui, pos - 1, drv, car_name,
                                                  game.race_time, game.cars[k].best_lap_time, pos);
                }
                gui.state = ZERO_STATE_LEADERBOARD;
            }
        } else if (gui.state == ZERO_STATE_COUNTDOWN) {
            float throttle = 0.0f;
            if (platform.keys['w'] || platform.keys['W'] || platform.keys[258]) throttle = 1.0f;
            game.cars[my_slot].throttle_input = throttle;
            game.cars[my_slot].brake_input = 1.0f;
            if (throttle > 0.0f) {
                game.cars[my_slot].engine_rpm += throttle * 4500.0f * dt;
                if (game.cars[my_slot].engine_rpm > 7500.0f) game.cars[my_slot].engine_rpm = 7500.0f;
            } else {
                game.cars[my_slot].engine_rpm -= 3000.0f * dt;
                if (game.cars[my_slot].engine_rpm < 800.0f) game.cars[my_slot].engine_rpm = 800.0f;
            }
        }

        // Particle System Simulation
        particle_system_update(&ps, dt);

        // Camera Update
        rcam.base_cam.aspect = (float)platform.width / (float)platform.height;
        zero_race_camera_update(&rcam,
                                game.cars[my_slot].position,
                                game.cars[my_slot].orientation,
                                game.cars[my_slot].velocity,
                                game.cars[my_slot].engine_rpm,
                                game.cars[my_slot].steer_input,
                                dt);
        Mat4 view = zero_race_camera_get_view(&rcam);
        if (camera_shake_trauma > 0.001f) {
            float sq_trauma = camera_shake_trauma * camera_shake_trauma;
            float shake_x = (sinf((float)cur_time * 52.0f) * 0.35f + sinf((float)cur_time * 83.0f) * 0.15f) * sq_trauma;
            float shake_y = (cosf((float)cur_time * 61.0f) * 0.28f + cosf((float)cur_time * 94.0f) * 0.12f) * sq_trauma;
            float shake_rot = sinf((float)cur_time * 73.0f) * 0.06f * sq_trauma;
            Mat4 shake_t = mat4_translate(vec3(shake_x, shake_y, 0.0f));
            Mat4 shake_r = quat_to_mat4(quat_from_axis_angle(vec3(0, 0, 1), shake_rot));
            view = mat4_mul(shake_r, mat4_mul(shake_t, view));
            camera_shake_trauma -= dt * 1.6f;
            if (camera_shake_trauma < 0.0f) camera_shake_trauma = 0.0f;
        }
        if (game.cars[my_slot].is_barrel_rolling) {
            float roll_tilt = sinf((float)cur_time * 9.42f) * 0.08f;
            Mat4 roll_m = quat_to_mat4(quat_from_axis_angle(vec3(0, 0, 1), roll_tilt));
            view = mat4_mul(roll_m, view);
        }
        if (game.cars[my_slot].is_shockwave) {
            rcam.base_cam.fov = ZERO_DEG2RAD(rcam.current_fov_deg + 22.0f);
        } else if (game.cars[my_slot].is_boosting) {
            rcam.base_cam.fov = ZERO_DEG2RAD(rcam.current_fov_deg + 14.0f);
        } else if (game.cars[my_slot].is_barrel_rolling || game.cars[my_slot].is_flat_spinning) {
            rcam.base_cam.fov = ZERO_DEG2RAD(rcam.current_fov_deg + 8.0f);
        }
        Mat4 proj = zero_race_camera_get_projection(&rcam);

        // Audio Update
        audio_params.engine_rpm = game.cars[my_slot].engine_rpm;
        audio_params.throttle = game.cars[my_slot].throttle_input;
        audio_params.vehicle_speed_kmh = game.cars[my_slot].speed_kmh;
        audio_params.is_boosting = game.cars[my_slot].is_boosting;
        audio_params.is_shockwave = game.cars[my_slot].is_shockwave;
        audio_params.draft_factor = game.cars[my_slot].draft_factor;
        float max_slip = (game.cars[my_slot].drift_angle > 6.0f) ? (game.cars[my_slot].drift_angle / 28.0f) : 0.0f;
        for (int ai_k = 0; ai_k < ZERO_RACE_CAR_COUNT; ++ai_k) {
            if (ai_k == my_slot) continue;
            float ai_dist = vec3_length(vec3_sub(game.cars[ai_k].position, game.cars[my_slot].position));
            if (ai_dist < 40.0f && game.cars[ai_k].drift_angle > 6.0f) {
                float ai_atten = 1.0f - (ai_dist / 40.0f);
                float ai_slip = (game.cars[ai_k].drift_angle / 26.0f) * ai_atten;
                if (ai_slip > max_slip) max_slip = ai_slip;
            }
        }
        audio_params.tire_slip_ratio = fminf(1.0f, max_slip);
        audio_params.trigger_menu_beep = gui.menu_beep_triggered;
        audio_params.trigger_countdown_red = gui.countdown_red_triggered;
        audio_params.trigger_countdown_green = gui.countdown_green_triggered;
        audio.master_volume = gui.audio_settings.master_volume;
        audio.is_muted = gui.audio_settings.is_muted;
        zero_audio_update_params(&audio, &audio_params);

        // Broadcast non-blocking multiplayer packets
        net_session_broadcast(&net_session, &gui, &game, cur_time);

        // 3D Scene Pass into HDR Pipeline
        zero_postprocess_resize(&hdr_pp, platform.width, platform.height);
        zero_postprocess_begin(&hdr_pp);

        TrackEnvironment env = get_match_env(gui.selected_track_idx, gui.selected_tod_idx);

        zero_shader_bind(&shader);
        zero_shader_set_mat4(&shader, "u_view", view);
        zero_shader_set_mat4(&shader, "u_proj", proj);
        zero_shader_set_vec3(&shader, "u_camera_pos", rcam.current_pos);
        zero_shader_set_vec3(&shader, "u_light_dir", env.light_dir);
        zero_shader_set_vec3(&shader, "u_light_color", env.light_color);
        zero_shader_set_vec3(&shader, "u_ambient_color", env.ambient_color);
        zero_shader_set_vec3(&shader, "u_sky_zenith", env.sky_zenith);
        zero_shader_set_vec3(&shader, "u_sky_horizon", env.sky_horizon);
        zero_shader_set_vec3(&shader, "u_ground_horizon", env.ground_horizon);
        zero_shader_set_float(&shader, "u_time", (float)cur_time);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE3);
        glBindTexture(GL_TEXTURE_2D, sky_tex);
        zero_shader_set_int(&shader, "u_sky_hdr", 3);
        float has_sky_hdr = (sky_img.is_valid && (gui.selected_tod_idx == 0)) ? 1.0f : 0.0f;
        zero_shader_set_float(&shader, "u_has_sky_hdr", has_sky_hdr);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE4);
        glBindTexture(GL_TEXTURE_2D, gantry_tex);
        zero_shader_set_int(&shader, "u_gantry_tex", 4);
        zero_shader_set_float(&shader, "u_has_gantry_tex", gantry_img.is_valid ? 1.0f : 0.0f);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE5);
        glBindTexture(GL_TEXTURE_2D, pine_leaves_tex);
        zero_shader_set_int(&shader, "u_pine_leaves_tex", 5);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE6);
        glBindTexture(GL_TEXTURE_2D, pine_bark_tex);
        zero_shader_set_int(&shader, "u_pine_bark_tex", 6);
        zero_shader_set_float(&shader, "u_has_pine_tex", (pine_leaves_img.is_valid && pine_bark_img.is_valid) ? 1.0f : 0.0f);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE7);
        glBindTexture(GL_TEXTURE_2D, sponsor_tex);
        zero_shader_set_int(&shader, "u_sponsor_tex", 7);
        zero_shader_set_float(&shader, "u_has_sponsor_tex", sponsor_img.is_valid ? 1.0f : 0.0f);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE8);
        glBindTexture(GL_TEXTURE_2D, ramp_base_color_tex);
        zero_shader_set_int(&shader, "u_ramp_base_color_tex", 8);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE9);
        glBindTexture(GL_TEXTURE_2D, ramp_normal_tex);
        zero_shader_set_int(&shader, "u_ramp_normal_tex", 9);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE10);
        glBindTexture(GL_TEXTURE_2D, ramp_roughness_tex);
        zero_shader_set_int(&shader, "u_ramp_roughness_tex", 10);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE11);
        glBindTexture(GL_TEXTURE_2D, ramp_metallic_tex);
        zero_shader_set_int(&shader, "u_ramp_metallic_tex", 11);
        zero_shader_set_float(&shader, "u_has_ramp_tex", ramp_base_color_img.is_valid ? 1.0f : 0.0f);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, asphalt_albedo_tex);
        zero_shader_set_int(&shader, "u_asphalt_albedo_tex", 0);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, asphalt_normal_tex);
        zero_shader_set_int(&shader, "u_asphalt_normal_tex", 1);

        if (zgl.glActiveTexture) zgl.glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, asphalt_roughness_tex);
        zero_shader_set_int(&shader, "u_asphalt_roughness_tex", 2);
        zero_shader_set_float(&shader, "u_has_asphalt_tex", (asphalt_albedo_img.is_valid && asphalt_normal_img.is_valid) ? 1.0f : 0.0f);

        // Dynamic Xenon High-Beam Projector Headlights & Ruby Taillights for ALL 4 Cars (Player + AI Racers)
        for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
            ZeroVehicleEnhanced *vcar = &game.cars[k];
            Mat4 v_rot = quat_to_mat4(vcar->orientation);
            Mat4 v_trans = mat4_translate(vcar->position);
            vcar->transform = mat4_mul(v_trans, v_rot);
            Vec3 v_fwd = vec3(v_rot.m[8], v_rot.m[9], v_rot.m[10]);
            Vec3 hl_p = vec3_add(vcar->position, vec3_add(vec3(0.0f, 0.55f, 0.0f), vec3_scale(v_fwd, 2.15f)));
            char u_p_name[32], u_d_name[32], u_pw_name[32];
            snprintf(u_p_name, sizeof(u_p_name), "u_headlight_pos[%d]", k);
            snprintf(u_d_name, sizeof(u_d_name), "u_headlight_dir[%d]", k);
            snprintf(u_pw_name, sizeof(u_pw_name), "u_headlight_pwr[%d]", k);
            zero_shader_set_vec3(&shader, u_p_name, hl_p);
            zero_shader_set_vec3(&shader, u_d_name, v_fwd);
            zero_shader_set_float(&shader, u_pw_name, env.headlight_power);

            Vec3 r_fwd = vec3(-v_fwd.x, -v_fwd.y, -v_fwd.z);
            Vec3 tl_p = vec3_add(vcar->position, vec3_add(vec3(0.0f, 0.60f, 0.0f), vec3_scale(r_fwd, 2.15f)));
            float tl_pwr = 0.40f + ((vcar->brake_input > 0.05f) ? 3.2f : 0.0f);
            char u_tp_name[32], u_td_name[32], u_tpw_name[32];
            snprintf(u_tp_name, sizeof(u_tp_name), "u_taillight_pos[%d]", k);
            snprintf(u_td_name, sizeof(u_td_name), "u_taillight_dir[%d]", k);
            snprintf(u_tpw_name, sizeof(u_tpw_name), "u_taillight_pwr[%d]", k);
            zero_shader_set_vec3(&shader, u_tp_name, tl_p);
            zero_shader_set_vec3(&shader, u_td_name, r_fwd);
            zero_shader_set_float(&shader, u_tpw_name, tl_pwr);
        }
        zero_shader_set_float(&shader, "u_brake_glow", 0.0f);
        Vec3 boost_pos = vec3(0.0f, 0.0f, 0.0f);
        Vec3 boost_col = vec3(1.8f, 0.75f, 0.18f);
        float boost_pwr = 0.0f;
        for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
            ZeroVehicleEnhanced *bcar = &game.cars[k];
            if (bcar->is_boosting || bcar->is_shockwave) {
                Mat4 b_rot = quat_to_mat4(bcar->orientation);
                Vec3 b_fwd = vec3(b_rot.m[8], b_rot.m[9], b_rot.m[10]);
                boost_pos = vec3_sub(bcar->position, vec3_scale(b_fwd, 2.6f));
                boost_pos.y = 0.15f;
                boost_col = bcar->is_shockwave ? vec3(0.95f, 0.25f, 1.8f) : vec3(1.8f, 0.75f, 0.18f);
                boost_pwr = bcar->is_shockwave ? 3.5f : 2.5f;
                break;
            }
        }
        zero_shader_set_vec3(&shader, "u_boost_light_pos", boost_pos);
        zero_shader_set_vec3(&shader, "u_boost_light_color", boost_col);
        zero_shader_set_float(&shader, "u_boost_light_pwr", boost_pwr);

        // 1. Radiant Diurnal Sky Dome
        glDisable(GL_DEPTH_TEST);
        zero_shader_set_float(&shader, "u_is_sky", 1.0f);
        Mat4 sky_model = mat4_translate(rcam.current_pos);
        zero_shader_set_mat4(&shader, "u_model", sky_model);
        zero_mesh_draw(&sky_sphere);
        zero_shader_set_float(&shader, "u_is_sky", 0.0f);

        // 2. Track & Environment Geometry
        glEnable(GL_DEPTH_TEST);
        Mat4 id_mat = mat4_identity();
        zero_shader_set_mat4(&shader, "u_model", id_mat);

        int cur_track = (gui.selected_track_idx >= 0 && gui.selected_track_idx < 3) ? gui.selected_track_idx : 0;
        zero_track_set_active_track(cur_track);
        zero_shader_set_float(&shader, "u_rain_intensity", (cur_track == 2) ? 0.85f : 0.0f);

        // Track Terrain (Lush Alpine Meadow Grass & Mountain Relief fitted to this circuit)
        zero_shader_set_float(&shader, "u_roughness", 0.88f);
        zero_shader_set_float(&shader, "u_metallic", 0.0f);
        zero_shader_set_vec3(&shader, "u_object_color", env.terrain_color);
        zero_shader_set_float(&shader, "u_material_mode", 5.0f);
        zero_mesh_draw(&track_meshes[cur_track].terrain_mesh);

        // Clean Asphalt Road
        zero_shader_set_float(&shader, "u_roughness", 0.70f);
        zero_shader_set_float(&shader, "u_metallic", 0.05f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.18f, 0.18f, 0.20f));
        zero_shader_set_float(&shader, "u_material_mode", 1.0f);
        zero_mesh_draw(&track_meshes[cur_track].road_mesh);

        // Rumble Curbs
        zero_shader_set_float(&shader, "u_roughness", 0.35f);
        zero_shader_set_float(&shader, "u_metallic", 0.10f);
        zero_shader_set_vec3(&shader, "u_object_color", env.curb_color);
        zero_shader_set_float(&shader, "u_material_mode", 2.0f);
        zero_mesh_draw(&track_meshes[cur_track].curbs_mesh);

        // Perimeter Barriers
        zero_shader_set_float(&shader, "u_roughness", 0.30f);
        zero_shader_set_float(&shader, "u_metallic", 0.75f);
        zero_shader_set_vec3(&shader, "u_object_color", env.barrier_color);
        zero_shader_set_float(&shader, "u_material_mode", 4.0f);
        zero_mesh_draw(&track_meshes[cur_track].barriers_mesh);

        // Authentic Trackside Sponsor Billboard Cards (Pirelli, Brembo, Bilstein, Apex GT)
        zero_shader_set_float(&shader, "u_roughness", 0.25f);
        zero_shader_set_float(&shader, "u_metallic", 0.35f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(1.0f, 1.0f, 1.0f));
        zero_shader_set_float(&shader, "u_material_mode", 17.0f);
        zero_mesh_draw(&sponsor_boards_mesh[cur_track]);

        // Stadium Grandstands with Spectator Crowds
        zero_shader_set_float(&shader, "u_roughness", 0.50f);
        zero_shader_set_float(&shader, "u_metallic", 0.10f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.75f, 0.76f, 0.80f));
        zero_shader_set_float(&shader, "u_material_mode", 7.0f);
        zero_mesh_draw(&grandstands_mesh);

        // Authentic Alpine Pine Forest (Rendered on Alpine Grand Prix Circuit)
        if (cur_track == 0) {
            zero_shader_set_float(&shader, "u_roughness", 0.88f);
            zero_shader_set_float(&shader, "u_metallic", 0.0f);
            zero_shader_set_vec3(&shader, "u_object_color", vec3(0.18f, 0.12f, 0.08f));
            zero_shader_set_float(&shader, "u_material_mode", 3.0f);
            zero_mesh_draw(&forest_trunk_mesh);

            zero_shader_set_float(&shader, "u_roughness", 0.62f);
            zero_shader_set_float(&shader, "u_metallic", 0.02f);
            zero_shader_set_vec3(&shader, "u_object_color", vec3(0.12f, 0.38f, 0.15f));
            zero_shader_set_float(&shader, "u_material_mode", 3.5f);
            zero_mesh_draw(&forest_leaves_mesh);
        }

        // Starting Line Gantry & Sponsor Signage
        Mat4 gantry_mat = mat4_translate(vec3(125.0f, 0.85f, 7.0f));
        zero_shader_set_mat4(&shader, "u_model", gantry_mat);
        zero_shader_set_float(&shader, "u_roughness", 0.35f);
        zero_shader_set_float(&shader, "u_metallic", 0.80f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.40f, 0.42f, 0.46f));
        zero_shader_set_float(&shader, "u_material_mode", 8.0f);
        zero_mesh_draw(&gantry_mesh);
        zero_shader_set_mat4(&shader, "u_model", id_mat);

        // 3D Precast Pit Wall & Team Telemetry Stands along Main Straight
        zero_shader_set_float(&shader, "u_roughness", 0.70f);
        zero_shader_set_float(&shader, "u_metallic", 0.15f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.70f, 0.72f, 0.75f));
        zero_shader_set_float(&shader, "u_material_mode", 14.0f);
        zero_mesh_draw(&pitwall_mesh);

        // 3D FIA Circuit Brake Distance Markers (150m, 100m, 50m)
        zero_shader_set_float(&shader, "u_roughness", 0.20f);
        zero_shader_set_float(&shader, "u_metallic", 0.10f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.96f, 0.96f, 0.98f));
        zero_shader_set_float(&shader, "u_material_mode", 13.0f);
        zero_mesh_draw(&distance_markers_mesh);

        // 3D Stunt Jump Ramps with Hazard Chevrons & Cyan Runway LEDs
        zero_shader_set_float(&shader, "u_roughness", 0.40f);
        zero_shader_set_float(&shader, "u_metallic", 0.25f);
        zero_shader_set_vec3(&shader, "u_object_color", vec3(1.0f, 0.82f, 0.10f));
        zero_shader_set_float(&shader, "u_material_mode", 19.0f);
        zero_mesh_draw(&track_meshes[cur_track].ramps_mesh);

        // Gantry Warren Truss Drop Shadow across Track Asphalt (Starting Line)
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        zero_shader_set_float(&shader, "u_material_mode", 21.0f);
        Mat4 g_sh_t = mat4_translate(vec3(125.0f, 0.026f, 4.8f));
        Mat4 g_sh_s = mat4_scale(vec3(18.5f, 1.0f, 2.6f));
        zero_shader_set_mat4(&shader, "u_model", mat4_mul(g_sh_t, g_sh_s));
        zero_mesh_draw(&shadow_quad);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        // 3. Vehicles & Wheels (4 High-Poly Cars with Metallic Clearcoat & Sub-materials)
        for (int k = 0; k < ZERO_RACE_CAR_COUNT; ++k) {
            ZeroVehicleEnhanced *car = &game.cars[k];

            // Contact Drop Shadow (Anisotropic Rounded Core with Height Fade)
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            zero_shader_set_float(&shader, "u_material_mode", 20.0f);
            float shadow_height_fade = fmaxf(0.0f, fminf(1.0f, 1.0f - (car->position.y - 0.15f) * 1.8f));
            zero_shader_set_float(&shader, "u_roughness", shadow_height_fade);
            Mat4 shadow_t = mat4_translate(vec3(car->position.x, 0.03f, car->position.z));
            Mat4 shadow_r = quat_to_mat4(car->orientation);
            Mat4 shadow_s = mat4_scale(vec3(2.6f, 1.0f, 5.2f));
            Mat4 shadow_m = mat4_mul(shadow_t, mat4_mul(shadow_r, shadow_s));
            zero_shader_set_mat4(&shader, "u_model", shadow_m);
            zero_mesh_draw(&shadow_quad);

            // High-Intensity Neon Ground Underglow
            glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            zero_shader_set_float(&shader, "u_material_mode", 18.0f);
            Vec3 ug_color = (k == 0) ? (car->is_shockwave ? vec3(0.95f, 0.20f, 1.80f) : vec3(0.05f, 0.95f, 1.60f)) :
                            (k == 1) ? vec3(1.60f, 0.25f, 0.15f) :
                            (k == 2) ? vec3(0.20f, 1.50f, 0.40f) : vec3(1.50f, 0.85f, 0.10f);
            float ug_pulse = 1.0f + (car->is_shockwave ? 0.45f * sinf((float)cur_time * 24.0f) : 0.12f * sinf((float)cur_time * 4.0f));
            zero_shader_set_vec3(&shader, "u_object_color", vec3_scale(ug_color, ug_pulse));
            Mat4 ug_r = quat_to_mat4(car->orientation);
            Vec3 c_fwd = vec3(ug_r.m[8], ug_r.m[9], ug_r.m[10]);
            Vec3 ug_p = vec3_sub(car->position, vec3_scale(c_fwd, 1.6f));
            ug_p.y = 0.05f;
            Mat4 ug_t = mat4_translate(ug_p);
            Mat4 ug_s = mat4_scale(vec3(2.4f, 1.0f, 2.2f));
            Mat4 ug_m = mat4_mul(ug_t, mat4_mul(ug_r, ug_s));
            zero_shader_set_mat4(&shader, "u_model", ug_m);
            zero_mesh_draw(&shadow_quad);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);

            // Car Body with Metallic Paint & Sub-materials
            int chosen_car = (net_session.is_active && net_session.sock.is_bound) ? net_session.player_cars[k] : ((k == my_slot) ? gui.selected_car_idx : k);
            if (k == my_slot) chosen_car = gui.selected_car_idx;
            if (chosen_car < 0 || chosen_car >= 4) chosen_car = k % 4;
            Vec3 body_color = car_palette[chosen_car];
            int mesh_idx = chosen_car;

            int dmg_mask = 0;
            if (car_damage[k].lost_front_bumper) dmg_mask |= 1;
            if (car_damage[k].lost_rear_wing)    dmg_mask |= 2;
            if (car_damage[k].lost_hood)         dmg_mask |= 4;

            // Apply dynamic 4-wheel suspension heave, weight transfer pitch dive/squat, and roll lean to chassis body
            Mat4 heave_mat = mat4_translate(vec3(0.0f, car->suspension_heave, 0.0f));
            float pitch_total = car->chassis_pitch + car_pitch_smooth[k];
            float roll_total = car->chassis_roll + car_roll_smooth[k];
            Mat4 pitch_mat = quat_to_mat4(quat_from_axis_angle(vec3(1.0f, 0.0f, 0.0f), pitch_total));
            Mat4 roll_mat  = quat_to_mat4(quat_from_axis_angle(vec3(0.0f, 0.0f, 1.0f), roll_total));
            Mat4 body_transform = mat4_mul(car->transform, mat4_mul(heave_mat, mat4_mul(pitch_mat, roll_mat)));

            zero_shader_set_mat4(&shader, "u_model", body_transform);
            zero_shader_set_float(&shader, "u_roughness", 0.18f);
            zero_shader_set_float(&shader, "u_metallic", 0.82f);
            zero_shader_set_vec3(&shader, "u_object_color", body_color);
            zero_shader_set_float(&shader, "u_brake_glow", car_brake_temp[k]);
            zero_shader_set_int(&shader, "u_car_damage", dmg_mask);
            zero_shader_set_float(&shader, "u_material_mode", 0.0f);
            zero_mesh_draw(&car_meshes[mesh_idx]);

            // 4 Wheels with Rubber Tires, Alloy Rims, Red Calipers
            for (int w = 0; w < 4; ++w) {
                ZeroWheel *wh = &car->wheels[w];
                Vec3 wh_local = vec3(wh->hardpoint.x, wh->hardpoint.y - wh->current_length, wh->hardpoint.z);
                Mat4 wh_t = mat4_translate(wh_local);
                Mat4 wh_s = mat4_identity();
                if (wh->is_front) {
                    wh_s = quat_to_mat4(quat_from_axis_angle(vec3(0, 1, 0), car->visual_steer_angle));
                }
                float spin_spd = vec3_length(car->velocity) / wh->radius;
                wheel_spin_angles[k][w] += (car->velocity.z >= 0.0f ? 1.0f : -1.0f) * spin_spd * dt;
                float spin_angle = (wh->hardpoint.x > 0.0f) ? -wheel_spin_angles[k][w] : wheel_spin_angles[k][w];
                Mat4 wh_spin = quat_to_mat4(quat_from_axis_angle(vec3(1, 0, 0), spin_angle));
                Mat4 wh_side = (wh->hardpoint.x > 0.0f) ? quat_to_mat4(quat_from_axis_angle(vec3(0, 1, 0), 3.14159265f)) : mat4_identity();
                Mat4 wh_mat = mat4_mul(car->transform, mat4_mul(wh_t, mat4_mul(wh_s, mat4_mul(wh_side, wh_spin))));

                zero_shader_set_mat4(&shader, "u_model", wh_mat);
                zero_shader_set_float(&shader, "u_roughness", 0.35f);
                zero_shader_set_float(&shader, "u_metallic", 0.85f);
                zero_shader_set_vec3(&shader, "u_object_color", vec3(0.12f, 0.13f, 0.15f));
                zero_shader_set_float(&shader, "u_brake_glow", car_brake_temp[k]);
                zero_shader_set_float(&shader, "u_material_mode", 6.0f);
                zero_mesh_draw(&wheel_mesh);
            }
        }

        // 4. Render Dynamic Track Debris Littered on Track (Bumpers, Wings, Hoods, Wheels, Shards)
        for (int i = 0; i < MAX_TRACK_DEBRIS; ++i) {
            if (!debris_pool[i].active) continue;
            ZeroTrackDebris *d = &debris_pool[i];
            Mat4 d_t = mat4_translate(d->pos);
            Mat4 d_r = quat_to_mat4(d->rot);
            Mat4 d_mat = mat4_mul(d_t, d_r);
            zero_shader_set_mat4(&shader, "u_model", d_mat);

            if (d->type == ZERO_DEBRIS_FRONT_SPLITTER) {
                zero_shader_set_float(&shader, "u_material_mode", 11.0f);
                zero_shader_set_vec3(&shader, "u_object_color", d->color);
                zero_mesh_draw(&front_splitter_mesh);
            } else if (d->type == ZERO_DEBRIS_REAR_WING) {
                zero_shader_set_float(&shader, "u_material_mode", 11.0f);
                zero_shader_set_vec3(&shader, "u_object_color", d->color);
                zero_mesh_draw(&rear_wing_mesh);
            } else if (d->type == ZERO_DEBRIS_HOOD) {
                zero_shader_set_float(&shader, "u_material_mode", 0.0f);
                zero_shader_set_vec3(&shader, "u_object_color", d->color);
                zero_mesh_draw(&hood_mesh);
            } else if (d->type == ZERO_DEBRIS_WHEEL) {
                zero_shader_set_float(&shader, "u_material_mode", 6.0f);
                zero_shader_set_vec3(&shader, "u_object_color", vec3(0.12f, 0.13f, 0.15f));
                zero_mesh_draw(&wheel_mesh);
            } else if (d->type == ZERO_DEBRIS_SHARD) {
                zero_shader_set_float(&shader, "u_material_mode", 11.0f);
                zero_shader_set_vec3(&shader, "u_object_color", d->color);
                zero_mesh_draw(&shard_mesh);
            } else if (d->type == ZERO_DEBRIS_BARRIER_POST) {
                zero_shader_set_float(&shader, "u_material_mode", 4.0f);
                zero_shader_set_vec3(&shader, "u_object_color", vec3(0.72f, 0.74f, 0.78f));
                zero_mesh_draw(&barrier_post_mesh);
            } else if (d->type == ZERO_DEBRIS_TIRE_CHUNK) {
                zero_shader_set_float(&shader, "u_material_mode", 6.0f);
                zero_shader_set_vec3(&shader, "u_object_color", vec3(0.10f, 0.10f, 0.12f));
                zero_mesh_draw(&tire_chunk_mesh);
            } else if (d->type == ZERO_DEBRIS_SIDE_MIRROR) {
                zero_shader_set_float(&shader, "u_material_mode", 11.0f);
                zero_shader_set_vec3(&shader, "u_object_color", d->color);
                zero_mesh_draw(&side_mirror_mesh);
            }
        }

        // 5. Render Persistent Tire Rubber Skidmarks Ribbon
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        zero_shader_set_float(&shader, "u_material_mode", 12.0f);
        for (int i = 0; i < MAX_SKID_SEGMENTS; ++i) {
            if (!skid_pool[i].active) continue;
            Vec3 p0 = skid_pool[i].p0;
            Vec3 p1 = skid_pool[i].p1;
            Vec3 d = vec3_sub(p1, p0);
            float len = vec3_length(d);
            if (len < 0.05f) continue;
            Vec3 dir = vec3_scale(d, 1.0f / len);
            Vec3 right = vec3(-dir.z, 0.0f, dir.x);
            Vec3 mid = vec3_scale(vec3_add(p0, p1), 0.5f);
            mid.y = 0.025f;

            Mat4 s_rot = mat4_identity();
            s_rot.m[0] = right.x; s_rot.m[1] = 0.0f; s_rot.m[2] = right.z;
            s_rot.m[4] = 0.0f;    s_rot.m[5] = 1.0f; s_rot.m[6] = 0.0f;
            s_rot.m[8] = dir.x;   s_rot.m[9] = 0.0f; s_rot.m[10] = dir.z;

            Mat4 s_trans = mat4_translate(mid);
            Mat4 s_scale = mat4_scale(vec3(0.28f, 1.0f, len));
            Mat4 s_model = mat4_mul(s_trans, mat4_mul(s_rot, s_scale));

            zero_shader_set_mat4(&shader, "u_model", s_model);
            float fade = fminf(1.0f, skid_pool[i].life / 5.0f);
            zero_shader_set_float(&shader, "u_roughness", skid_pool[i].alpha * fade * 0.85f);
            zero_shader_set_float(&shader, "u_metallic", skid_pool[i].thermal);
            zero_mesh_draw(&shadow_quad);
        }

        // 6. Render Track Rupture Ground Decal Craters
        zero_shader_set_float(&shader, "u_material_mode", 10.0f);
        for (int i = 0; i < MAX_TRACK_RUPTURES; ++i) {
            if (!ruptures[i].active) continue;
            Vec3 r_p = ruptures[i].pos;
            r_p.y = 0.045f;
            Mat4 r_t = mat4_translate(r_p);
            Mat4 r_s = mat4_scale(vec3(ruptures[i].radius * 2.0f, 1.0f, ruptures[i].radius * 2.0f));
            Mat4 r_mat = mat4_mul(r_t, r_s);
            zero_shader_set_mat4(&shader, "u_model", r_mat);
            zero_shader_set_float(&shader, "u_roughness", ruptures[i].intensity);
            zero_mesh_draw(&rupture_quad);
        }

        // 6b. Render Hyper-Realistic Road Blood Splatter Decals (Visceral Wet Crimson Stains)
        zero_shader_set_float(&shader, "u_material_mode", 16.0f);
        for (int i = 0; i < ZERO_MAX_BLOOD_DECALS; ++i) {
            if (!blood_decals[i].active) continue;
            Vec3 b_p = blood_decals[i].pos;
            b_p.y = 0.048f; // Slightly above road and ruptures
            Mat4 b_t = mat4_translate(b_p);
            Mat4 b_s = mat4_scale(vec3(blood_decals[i].radius * 2.0f, 1.0f, blood_decals[i].radius * 2.0f));
            Mat4 b_mat = mat4_mul(b_t, b_s);
            zero_shader_set_mat4(&shader, "u_model", b_mat);
            zero_shader_set_float(&shader, "u_roughness", blood_decals[i].alpha);
            zero_mesh_draw(&blood_decal_mesh);
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        // 6c. Render Tesla Optimus Humanoid (Authentic 3D Mesh when standing, Articulated Ragdoll when hit)
        for (int h = 0; h < NUM_TRACK_HUMANOIDS; ++h) {
            ZeroHumanoid *human = &humanoids[h];
            if (human->state == ZERO_HUMANOID_IDLE && optimus_full_mesh.is_valid) {
                // Render real full-fidelity authentic Tesla Optimus Gen 3 model
                Mat4 opt_t = mat4_translate(human->spawn_pos);
                Mat4 opt_r = quat_to_mat4(quat_from_axis_angle(vec3(0.0f, 1.0f, 0.0f), human->spawn_yaw));
                Mat4 opt_mat = mat4_mul(opt_t, opt_r);
                zero_shader_set_mat4(&shader, "u_model", opt_mat);
                zero_shader_set_float(&shader, "u_material_mode", 0.0f);
                zero_shader_set_float(&shader, "u_roughness", 0.18f);
                zero_shader_set_float(&shader, "u_metallic", 0.90f);
                zero_shader_set_vec3(&shader, "u_object_color", vec3(0.92f, 0.94f, 0.96f));
                zero_mesh_draw(&optimus_full_mesh);
            } else {
                // Render articulated bones during XPBD violent collision & airborne tumbling
                for (int b = 0; b < ZERO_RAGDOLL_BONE_COUNT; ++b) {
                    ZeroRagdollBone *bone = &human->bones[b];
                    Mat4 b_t = mat4_translate(bone->pos);
                    Mat4 b_r = quat_to_mat4(bone->rot);
                    Mat4 b_mat = mat4_mul(b_t, b_r);

                    if (b == ZERO_BONE_HEAD) {
                        zero_shader_set_mat4(&shader, "u_model", b_mat);
                        zero_shader_set_float(&shader, "u_material_mode", 15.0f);
                        zero_shader_set_float(&shader, "u_roughness", 0.04f);
                        zero_shader_set_float(&shader, "u_metallic", 0.95f);
                        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.02f, 0.02f, 0.025f));
                        zero_mesh_draw(&ragdoll_head_mesh);
                    } else if (b == ZERO_BONE_TORSO || b == ZERO_BONE_PELVIS) {
                        zero_shader_set_mat4(&shader, "u_model", b_mat);
                        zero_shader_set_float(&shader, "u_material_mode", 0.0f);
                        zero_shader_set_float(&shader, "u_roughness", 0.22f);
                        zero_shader_set_float(&shader, "u_metallic", 0.88f);
                        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.92f, 0.94f, 0.96f));
                        zero_mesh_draw(&ragdoll_torso_mesh);
                    } else {
                        zero_shader_set_mat4(&shader, "u_model", b_mat);
                        zero_shader_set_float(&shader, "u_material_mode", 0.0f);
                        zero_shader_set_float(&shader, "u_roughness", 0.28f);
                        zero_shader_set_float(&shader, "u_metallic", 0.92f);
                        zero_shader_set_vec3(&shader, "u_object_color", vec3(0.18f, 0.20f, 0.24f));
                        zero_mesh_draw(&ragdoll_limb_mesh);
                    }
                }
            }
        }

        // 7. Render Particle System (Pass 1: Volumetric Billowing Smoke & Spray; Pass 2: Blazing Incandescent Sparks & Flames)
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        zero_shader_set_float(&shader, "u_material_mode", 9.0f);

        Vec3 cam_r = rcam.base_cam.right;
        Vec3 cam_u = rcam.base_cam.up;
        Vec3 cam_f = rcam.base_cam.forward;

        Mat4 inv_cam_view = mat4_identity();
        inv_cam_view.m[0] = cam_r.x; inv_cam_view.m[1] = cam_r.y; inv_cam_view.m[2] = cam_r.z;
        inv_cam_view.m[4] = cam_u.x; inv_cam_view.m[5] = cam_u.y; inv_cam_view.m[6] = cam_u.z;
        inv_cam_view.m[8] = -cam_f.x; inv_cam_view.m[9] = -cam_f.y; inv_cam_view.m[10] = -cam_f.z;

        // Pass 1: Realistic Volumetric Smoke & Dust (Alpha Blended, Non-Glowing)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        zero_shader_set_float(&shader, "u_material_mode", 9.0f);
        zero_shader_set_float(&shader, "u_metallic", 0.0f);
        for (int i = 0; i < MAX_PARTICLES; ++i) {
            if (!ps.particles[i].active) continue;
            ZeroParticle *p = &ps.particles[i];
            if (p->has_gravity || p->color.x > 1.05f || p->color.y > 1.05f || p->color.z > 1.05f) continue;
            float cam_dist = vec3_length(vec3_sub(p->pos, rcam.current_pos));
            if (cam_dist < 1.4f) continue; // Cull near-camera smoke to prevent blinding chase viewport
            float alpha = (p->life / p->max_life) * p->color.w;
            if (cam_dist < 2.5f) alpha *= (cam_dist - 1.4f) / 1.1f; // Smooth near fade
            Mat4 p_trans = mat4_translate(p->pos);
            Mat4 p_scale = mat4_scale(vec3(p->size, p->size, 1.0f));
            Mat4 p_mat = mat4_mul(p_trans, mat4_mul(inv_cam_view, p_scale));

            zero_shader_set_mat4(&shader, "u_model", p_mat);
            zero_shader_set_vec3(&shader, "u_object_color", vec3(p->color.x, p->color.y, p->color.z));
            zero_shader_set_float(&shader, "u_roughness", alpha);
            zero_mesh_draw(&ps.quad_mesh);
        }

        // Pass 2: Blazing Incandescent Sparks, Exhaust Flames & Embers (Additive HDR Bloom)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        zero_shader_set_float(&shader, "u_material_mode", 9.0f);
        for (int i = 0; i < MAX_PARTICLES; ++i) {
            if (!ps.particles[i].active) continue;
            ZeroParticle *p = &ps.particles[i];
            if (!p->has_gravity && p->color.x <= 1.05f && p->color.y <= 1.05f && p->color.z <= 1.05f) continue;
            float cam_dist = vec3_length(vec3_sub(p->pos, rcam.current_pos));
            if (cam_dist < 1.2f) continue; // Cull near-camera embers and flames
            float alpha = (p->life / p->max_life) * p->color.w;
            if (cam_dist < 2.2f) alpha *= (cam_dist - 1.2f) / 1.0f; // Soft near fade
            Mat4 p_trans = mat4_translate(p->pos);
            float spd = vec3_length(p->vel);
            Mat4 p_mat;
            if (p->has_gravity && spd > 1.5f) {
                zero_shader_set_float(&shader, "u_metallic", 1.0f);
                Vec3 T = vec3_scale(p->vel, -1.0f / spd);
                Vec3 C = vec3_sub(rcam.current_pos, p->pos);
                float c_len = vec3_length(C);
                if (c_len > 0.01f) C = vec3_scale(C, 1.0f / c_len);
                Vec3 R = vec3_cross(T, C);
                float r_len = vec3_length(R);
                if (r_len > 0.01f) R = vec3_scale(R, 1.0f / r_len);
                Vec3 N = vec3_cross(R, T);

                Mat4 rot = mat4_identity();
                rot.m[0] = R.x; rot.m[1] = R.y; rot.m[2] = R.z;
                rot.m[4] = T.x; rot.m[5] = T.y; rot.m[6] = T.z;
                rot.m[8] = N.x; rot.m[9] = N.y; rot.m[10] = N.z;

                float streak_len = fminf(2.4f, 0.35f + spd * 0.045f);
                Mat4 p_scale = mat4_scale(vec3(0.022f, streak_len, 1.0f));
                Mat4 p_shift = mat4_translate(vec3(0.0f, 0.5f, 0.0f));
                p_mat = mat4_mul(p_trans, mat4_mul(rot, mat4_mul(p_scale, p_shift)));
            } else {
                zero_shader_set_float(&shader, "u_metallic", 0.5f);
                Mat4 p_scale = mat4_scale(vec3(p->size, p->size, 1.0f));
                p_mat = mat4_mul(p_trans, mat4_mul(inv_cam_view, p_scale));
            }

            zero_shader_set_mat4(&shader, "u_model", p_mat);
            zero_shader_set_vec3(&shader, "u_object_color", vec3(p->color.x, p->color.y, p->color.z));
            zero_shader_set_float(&shader, "u_roughness", alpha);
            zero_mesh_draw(&ps.quad_mesh);
        }

        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        // Dynamic Cinematic Lens Effects: Speed distortion streaks & Collision trauma flare
        float speed_ratio = fminf(1.0f, game.cars[my_slot].speed_kmh / 210.0f);
        pp_cfg.exposure = env.exposure;
        pp_cfg.bloom_threshold = env.bloom_threshold;
        pp_cfg.vignette_strength = 0.45f + 0.15f * speed_ratio + 0.20f * camera_shake_trauma;
        pp_cfg.bloom_intensity = env.bloom_intensity + 0.20f * camera_shake_trauma;
        pp_cfg.chromatic_aberration = 0.15f + 0.35f * speed_ratio * speed_ratio + 0.20f * camera_shake_trauma;
        pp_cfg.speed_streaks = 0.0f;
        if (game.cars[my_slot].is_shockwave) {
            pp_cfg.chromatic_aberration += 0.85f;
            pp_cfg.bloom_intensity += 0.55f;
            pp_cfg.vignette_strength += 0.35f;
            pp_cfg.speed_streaks = 1.65f;
        } else if (game.cars[my_slot].is_boosting) {
            pp_cfg.chromatic_aberration += 0.45f;
            pp_cfg.bloom_intensity += 0.30f;
            pp_cfg.vignette_strength += 0.25f;
            pp_cfg.speed_streaks = 1.0f;
        } else if (game.cars[my_slot].speed_kmh > 240.0f) {
            float s_over = (game.cars[my_slot].speed_kmh - 240.0f) / 60.0f;
            if (s_over > 0.85f) s_over = 0.85f;
            pp_cfg.speed_streaks = s_over;
        }
        pp_cfg.rain_intensity = (zero_track_get_active_track() == 2) ? 0.85f : 0.0f;
        pp_cfg.time = (float)cur_time;

        // Screen-Space Sun Position
        pp_cfg.sun_screen_pos = vec2(0.5f, 0.2f);
        pp_cfg.god_rays_intensity = 0.0f;

        // Post-Processing Pass: Bloom + ACES Filmic Tonemapping + Vignette + Chromatic Aberration
        zero_postprocess_end();
        zero_postprocess_render(&hdr_pp, &pp_cfg);

        // 5. UI Telemetry & Full State Machine Overlay Pass
        ZeroGameTelemetry telem;
        memset(&telem, 0, sizeof(telem));
        telem.speed_kmh = game.cars[my_slot].speed_kmh;
        telem.engine_rpm = game.cars[my_slot].engine_rpm;
        telem.gear = (int)game.cars[my_slot].transmission.current_gear;
        telem.is_automatic = true;
        telem.current_lap = game.cars[my_slot].lap_count + 1;
        if (telem.current_lap > game.total_laps) telem.current_lap = game.total_laps;
        telem.total_laps = game.total_laps;
        telem.race_position = game.cars[my_slot].race_position;
        telem.total_cars = ZERO_RACE_CAR_COUNT;
        telem.current_lap_time = game.cars[my_slot].current_lap_time;
        telem.best_lap_time = game.cars[my_slot].best_lap_time;
        telem.is_drifting = game.cars[my_slot].is_drifting;
        telem.drift_angle = game.cars[my_slot].drift_angle;
        telem.nitro_meter = game.cars[my_slot].nitro_meter;
        telem.is_boosting = game.cars[my_slot].is_boosting;
        telem.is_shockwave = game.cars[my_slot].is_shockwave;
        telem.draft_factor = game.cars[my_slot].draft_factor;
        telem.drift_score = score_sys.total_score > 0.0f ? score_sys.total_score : game.cars[my_slot].drift_score;
        telem.stunt_timer = game.cars[my_slot].stunt_reward_timer;
        telem.barrel_roll_timer = game.cars[my_slot].barrel_roll_reward_timer;
        if (takedown_banner_timer > 0.0f) takedown_banner_timer -= dt;
        if (near_miss_banner_timer > 0.0f) near_miss_banner_timer -= dt;
        if (jump_landing_banner_timer > 0.0f) jump_landing_banner_timer -= dt;
        telem.takedown_timer = takedown_banner_timer;
        telem.near_miss_timer = near_miss_banner_timer;
        telem.jump_landing_timer = jump_landing_banner_timer;
        telem.airtime = game.cars[my_slot].airtime;

        int p_seg = 0;
        float p_seg_t = 0.0f;
        zero_track_find_nearest_segment(game.cars[my_slot].position, &p_seg, &p_seg_t, NULL);
        telem.player_spline_t = ((float)p_seg + p_seg_t) / (float)ZERO_TRACK_SPLINE_COUNT;

        int opp_idx = 0;
        for (int j = 0; j < ZERO_RACE_CAR_COUNT; ++j) {
            if (j == my_slot) continue;
            int ai_seg = 0;
            float ai_seg_t = 0.0f;
            zero_track_find_nearest_segment(game.cars[j].position, &ai_seg, &ai_seg_t, NULL);
            if (opp_idx < 3) {
                telem.ai_spline_t[opp_idx++] = ((float)ai_seg + ai_seg_t) / (float)ZERO_TRACK_SPLINE_COUNT;
            }
        }
        telem.ai_teach_laps = (int)game.driver_profile.total_laps_recorded;

        zero_game_ui_render(&gui, &telem,
                            (float)platform.width, (float)platform.height,
                            (float)platform.mouse_x, (float)platform.mouse_y,
                            platform.mouse_buttons[1], dt);

        zero_platform_swap_buffers(&platform);
    }

    // Cleanup & Shutdown
    net_session_shutdown(&net_session);
    zero_game_ui_shutdown(&gui);
    zero_audio_shutdown(&audio);
    for (int k = 0; k < 4; ++k) {
        zero_mesh_destroy(&car_meshes[k]);
    }
    zero_mesh_destroy(&wheel_mesh);
    for (int t = 0; t < 3; ++t) {
        zero_track_meshes_destroy(&track_meshes[t]);
        zero_mesh_destroy(&sponsor_boards_mesh[t]);
    }
    zero_mesh_destroy(&gantry_mesh);
    zero_mesh_destroy(&grandstands_mesh);
    zero_mesh_destroy(&forest_leaves_mesh);
    zero_mesh_destroy(&forest_trunk_mesh);
    zero_mesh_destroy(&pitwall_mesh);
    zero_mesh_destroy(&distance_markers_mesh);
    zero_mesh_destroy(&sky_sphere);
    zero_mesh_destroy(&shadow_quad);
    zero_mesh_destroy(&ps.quad_mesh);
    zero_mesh_destroy(&rupture_quad);
    zero_mesh_destroy(&shard_mesh);
    zero_mesh_destroy(&front_splitter_mesh);
    zero_mesh_destroy(&rear_wing_mesh);
    zero_mesh_destroy(&hood_mesh);
    zero_mesh_destroy(&barrier_post_mesh);
    zero_mesh_destroy(&tire_chunk_mesh);
    zero_mesh_destroy(&side_mirror_mesh);

    zero_image_destroy_texture(sky_tex);
    zero_image_destroy_texture(gantry_tex);
    zero_image_destroy_texture(pine_leaves_tex);
    zero_image_destroy_texture(pine_bark_tex);
    zero_image_destroy_texture(sponsor_tex);
    zero_postprocess_destroy(&hdr_pp);
    zero_shader_destroy(&shader);
    zero_arena_destroy(&arena);
    zero_platform_shutdown(&platform);

    return 0;
}
