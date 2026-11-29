#ifndef ZERO_VFX_POOL_H
#define ZERO_VFX_POOL_H

#include "zero_core.h"
#include "zero_math.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZERO_MAX_SKIDMARK_POINTS   2048
#define ZERO_MAX_SPARK_PARTICLES   512
#define ZERO_MAX_NITRO_RIBBONS     128

typedef struct ZeroSkidPoint {
    Vec3 left_pos;
    Vec3 right_pos;
    float alpha;
    float tire_temp;
    bool is_active;
} ZeroSkidPoint;

typedef struct ZeroSkidmarkPool {
    ZeroSkidPoint points[ZERO_MAX_SKIDMARK_POINTS];
    int head_idx;
    int count;
} ZeroSkidmarkPool;

typedef struct ZeroSparkParticle {
    Vec3 position;
    Vec3 velocity;
    float life;
    float max_life;
    Vec3 color;
} ZeroSparkParticle;

typedef struct ZeroSparkPool {
    ZeroSparkParticle sparks[ZERO_MAX_SPARK_PARTICLES];
    int active_count;
} ZeroSparkPool;

static inline ZeroSkidmarkPool zero_skidmark_pool_create(void) {
    ZeroSkidmarkPool pool;
    pool.head_idx = 0;
    pool.count = 0;
    for (int i = 0; i < ZERO_MAX_SKIDMARK_POINTS; ++i) {
        pool.points[i].alpha = 0.0f;
        pool.points[i].is_active = false;
        pool.points[i].tire_temp = 20.0f;
    }
    return pool;
}

static inline void zero_skidmark_pool_add(
    ZeroSkidmarkPool *pool,
    Vec3 left,
    Vec3 right,
    float alpha,
    float temp
) {
    if (!pool) return;
    int idx = pool->head_idx;
    pool->points[idx].left_pos = left;
    pool->points[idx].right_pos = right;
    pool->points[idx].alpha = fmaxf(0.0f, fminf(1.0f, alpha));
    pool->points[idx].tire_temp = temp;
    pool->points[idx].is_active = true;

    pool->head_idx = (pool->head_idx + 1) % ZERO_MAX_SKIDMARK_POINTS;
    if (pool->count < ZERO_MAX_SKIDMARK_POINTS) {
        pool->count++;
    }
}

static inline ZeroSparkPool zero_spark_pool_create(void) {
    ZeroSparkPool pool;
    pool.active_count = 0;
    for (int i = 0; i < ZERO_MAX_SPARK_PARTICLES; ++i) {
        pool.sparks[i].life = 0.0f;
    }
    return pool;
}

static inline void zero_spark_pool_emit(
    ZeroSparkPool *pool,
    Vec3 pos,
    Vec3 vel,
    float life,
    Vec3 color
) {
    if (!pool || pool->active_count >= ZERO_MAX_SPARK_PARTICLES) return;
    int idx = pool->active_count++;
    pool->sparks[idx].position = pos;
    pool->sparks[idx].velocity = vel;
    pool->sparks[idx].life = life;
    pool->sparks[idx].max_life = life;
    pool->sparks[idx].color = color;
}

static inline void zero_spark_pool_update(ZeroSparkPool *pool, float dt) {
    if (!pool || dt <= 0.0f) return;
    int alive = 0;
    for (int i = 0; i < pool->active_count; ++i) {
        pool->sparks[i].life -= dt;
        if (pool->sparks[i].life > 0.0f) {
            pool->sparks[i].position = vec3_add(pool->sparks[i].position, vec3_scale(pool->sparks[i].velocity, dt));
            pool->sparks[i].velocity.y -= 9.81f * dt; // Gravity
            if (alive != i) {
                pool->sparks[alive] = pool->sparks[i];
            }
            alive++;
        }
    }
    pool->active_count = alive;
}

#ifdef __cplusplus
}
#endif

#endif // ZERO_VFX_POOL_H
