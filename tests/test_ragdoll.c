#include "zero_ragdoll.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define TEST_ASSERT(cond, msg) do { \
    if (!(cond)) { \
        printf("[FAIL] %s (Line %d): %s\n", __FILE__, __LINE__, msg); \
        exit(1); \
    } else { \
        printf("[PASS] %s\n", msg); \
    } \
} while (0)

int main(void) {
    printf("=== ZERO DRIFT: APEX — TESLA OPTIMUS RAGDOLL PHYSICS VERIFICATION ===\n\n");

    ZeroHumanoid human;
    zero_humanoid_init(&human, vec3(124.0f, 0.0f, 25.0f), 0.0f, true);

    TEST_ASSERT(human.state == ZERO_HUMANOID_IDLE, "Humanoid initializes in IDLE state");
    TEST_ASSERT(human.is_robot == true, "Optimus flag set to true");
    TEST_ASSERT(human.constraint_count >= 10, "Humanoid has at least 10 XPBD articulated constraints");

    // Check bone setup
    TEST_ASSERT(human.bones[ZERO_BONE_HEAD].mass > 0.0f, "Head has positive mass");
    TEST_ASSERT(human.bones[ZERO_BONE_TORSO].mass > human.bones[ZERO_BONE_HEAD].mass, "Torso is heavier than head");
    TEST_ASSERT(human.bones[ZERO_BONE_HEAD].pos.y > human.bones[ZERO_BONE_PELVIS].pos.y, "Head is above pelvis in upright pose");
    TEST_ASSERT(human.bones[ZERO_BONE_PELVIS].pos.y > human.bones[ZERO_BONE_SHIN_L].pos.y, "Pelvis is above shins in upright pose");

    // Test idle update
    Vec3 initial_head_pos = human.bones[ZERO_BONE_HEAD].pos;
    zero_humanoid_update(&human, 0.016f);
    TEST_ASSERT(human.state == ZERO_HUMANOID_IDLE, "Humanoid remains in IDLE during regular tick");
    TEST_ASSERT(human.center_pos.y > 0.5f, "Center position remains above ground");

    // Test car collision
    Vec3 car_pos = vec3(124.0f, 0.5f, 24.5f); // Car approaching at high speed
    Quat car_rot = quat_identity();
    Vec3 car_vel = vec3(0.0f, 0.0f, 45.0f); // ~162 km/h
    Vec3 impact_pos = vec3(0.0f, 0.0f, 0.0f);
    Vec3 impact_vel = vec3(0.0f, 0.0f, 0.0f);

    bool hit = zero_humanoid_check_car_collision(&human, car_pos, car_rot, car_vel,
                                                 4.6f, 2.0f, 1.2f,
                                                 &impact_pos, &impact_vel);
    TEST_ASSERT(hit == true, "Car collision detected by narrowphase OBB");
    TEST_ASSERT(human.state == ZERO_HUMANOID_RAGDOLL, "State transitions to ZERO_HUMANOID_RAGDOLL upon impact");
    TEST_ASSERT(human.bones[ZERO_BONE_TORSO].vel.z > 30.0f, "Torso receives high forward kinetic impulse");
    TEST_ASSERT(human.bones[ZERO_BONE_TORSO].vel.y > 4.0f, "Torso receives upward kinetic lift launch");

    // Run 60 ragdoll simulation steps (1 second of physics)
    float initial_dist_torso_head = vec3_length(vec3_sub(human.bones[ZERO_BONE_HEAD].pos, human.bones[ZERO_BONE_TORSO].pos));
    for (int t = 0; t < 60; ++t) {
        zero_humanoid_update(&human, 1.0f / 60.0f);
        // Verify no bone fell through floor
        for (int b = 0; b < ZERO_RAGDOLL_BONE_COUNT; ++b) {
            TEST_ASSERT(human.bones[b].pos.y >= human.bones[b].radius - 0.01f, "No bone falls through ground surface");
        }
    }

    // Verify distance constraint preserved within 20% tolerance during intense tumble
    float tumbled_dist_torso_head = vec3_length(vec3_sub(human.bones[ZERO_BONE_HEAD].pos, human.bones[ZERO_BONE_TORSO].pos));
    float constraint_error = fabsf(tumbled_dist_torso_head - initial_dist_torso_head);
    TEST_ASSERT(constraint_error < 0.10f, "Head-to-torso constraint preserved during 60-tick violent ragdoll tumble");

    // Run until settled (300 more ticks)
    for (int t = 0; t < 300; ++t) {
        zero_humanoid_update(&human, 1.0f / 60.0f);
    }
    TEST_ASSERT(human.state == ZERO_HUMANOID_SETTLED, "Ragdoll comes to rest and transitions to SETTLED state");

    // Test reset
    zero_humanoid_reset(&human);
    TEST_ASSERT(human.state == ZERO_HUMANOID_IDLE, "Humanoid cleanly resets back to IDLE state");
    TEST_ASSERT(fabsf(human.bones[ZERO_BONE_HEAD].pos.y - initial_head_pos.y) < 0.05f, "Head position restored after reset");

    printf("\n=== ALL TESLA OPTIMUS RAGDOLL PHYSICS TESTS PASSED ===\n");
    return 0;
}
