#ifndef ZERO_RAGDOLL_H
#define ZERO_RAGDOLL_H

#include "zero_math.h"
#include "zero_mesh.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum ZeroRagdollBoneId {
    ZERO_BONE_HEAD = 0,
    ZERO_BONE_TORSO,
    ZERO_BONE_PELVIS,
    ZERO_BONE_UPPER_ARM_L,
    ZERO_BONE_FOREARM_L,
    ZERO_BONE_UPPER_ARM_R,
    ZERO_BONE_FOREARM_R,
    ZERO_BONE_THIGH_L,
    ZERO_BONE_SHIN_L,
    ZERO_BONE_THIGH_R,
    ZERO_BONE_SHIN_R,
    ZERO_RAGDOLL_BONE_COUNT
} ZeroRagdollBoneId;

typedef struct ZeroRagdollBone {
    Vec3 pos;
    Vec3 prev_pos;
    Vec3 vel;
    Quat rot;
    Vec3 ang_vel;
    Vec3 half_size;
    float mass;
    float inv_mass;
    float radius;
} ZeroRagdollBone;

typedef struct ZeroRagdollConstraint {
    int bone_a;
    int bone_b;
    float target_dist;
    float stiffness;
} ZeroRagdollConstraint;

#define ZERO_RAGDOLL_MAX_CONSTRAINTS 24

typedef enum ZeroHumanoidState {
    ZERO_HUMANOID_IDLE = 0,
    ZERO_HUMANOID_RAGDOLL,
    ZERO_HUMANOID_SETTLED
} ZeroHumanoidState;

typedef struct ZeroHumanoid {
    ZeroHumanoidState state;
    bool is_robot;
    Vec3 spawn_pos;
    float spawn_yaw;
    float walk_phase;
    float air_time;
    float settle_timer;
    float total_damage;
    Vec3 center_pos;
    float bounding_radius;

    ZeroRagdollBone bones[ZERO_RAGDOLL_BONE_COUNT];
    ZeroRagdollConstraint constraints[ZERO_RAGDOLL_MAX_CONSTRAINTS];
    int constraint_count;
} ZeroHumanoid;

typedef struct ZeroBloodDecal {
    Vec3 pos;
    float radius;
    float rotation;
    float alpha;
    int pattern;
    bool active;
} ZeroBloodDecal;

#define ZERO_MAX_BLOOD_DECALS 128

/* Ragdoll Lifecycle & Simulation */
void zero_humanoid_init(ZeroHumanoid *human, Vec3 spawn_pos, float yaw, bool is_robot);
void zero_humanoid_reset(ZeroHumanoid *human);
void zero_humanoid_update(ZeroHumanoid *human, float dt);
bool zero_humanoid_check_car_collision(ZeroHumanoid *human,
                                      Vec3 car_pos, Quat car_rot, Vec3 car_vel,
                                      float car_length, float car_width, float car_height,
                                      Vec3 *out_impact_pos, Vec3 *out_impact_vel);

/* Procedural Optimus / Humanoid Mesh Generation */
ZeroMesh zero_ragdoll_create_head_mesh(void);
ZeroMesh zero_ragdoll_create_torso_mesh(void);
ZeroMesh zero_ragdoll_create_limb_mesh(void);
ZeroMesh zero_ragdoll_create_decal_mesh(void);

/* Blood Decal Simulation */
void zero_blood_decal_spawn(ZeroBloodDecal *decals, Vec3 pos, float radius);
void zero_blood_decal_update(ZeroBloodDecal *decals, float dt);

#ifdef __cplusplus
}
#endif

#endif /* ZERO_RAGDOLL_H */
