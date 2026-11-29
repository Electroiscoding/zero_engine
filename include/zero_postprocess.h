#ifndef ZERO_POSTPROCESS_H
#define ZERO_POSTPROCESS_H

#include "zero_core.h"
#include "zero_math.h"
#include "zero_shader.h"
#include "zero_mesh.h"

#define ZERO_BLOOM_MIP_LEVELS 6

typedef struct ZeroPostProcessConfig {
    float exposure;
    float bloom_intensity;
    float bloom_threshold;
    float vignette_strength;
    float chromatic_aberration;
    float speed_streaks;
    float rain_intensity;
    float time;
    Vec2 sun_screen_pos;
    float god_rays_intensity;
} ZeroPostProcessConfig;

typedef struct ZeroHDRPipeline {
    uint32_t width;
    uint32_t height;

    /* Main Scene HDR Framebuffer (RGBA16F color + Depth) */
    GLuint scene_fbo;
    GLuint scene_color_tex;
    GLuint scene_depth_rbo;

    /* Bloom Pyramid FBOs & Textures */
    GLuint bloom_fbo[ZERO_BLOOM_MIP_LEVELS];
    GLuint bloom_tex[ZERO_BLOOM_MIP_LEVELS];
    uint32_t bloom_w[ZERO_BLOOM_MIP_LEVELS];
    uint32_t bloom_h[ZERO_BLOOM_MIP_LEVELS];

    /* Shaders */
    ZeroShader bright_filter_shader;
    ZeroShader blur_shader;
    ZeroShader composite_shader;

    /* Fullscreen Screen-Space Quad */
    ZeroMesh fs_quad;

    bool is_initialized;
} ZeroHDRPipeline;

bool zero_postprocess_init(ZeroHDRPipeline *pp, uint32_t width, uint32_t height);
void zero_postprocess_begin(ZeroHDRPipeline *pp);
void zero_postprocess_end(void);
void zero_postprocess_render(ZeroHDRPipeline *pp, const ZeroPostProcessConfig *cfg);
void zero_postprocess_resize(ZeroHDRPipeline *pp, uint32_t width, uint32_t height);
void zero_postprocess_destroy(ZeroHDRPipeline *pp);

#endif
