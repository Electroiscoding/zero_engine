#include "zero_postprocess.h"
#include "zero_gl_loader.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static ZeroMesh create_fullscreen_quad(void) {
    ZeroVertex verts[4] = {
        {{-1.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{ 1.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{ 1.0f,  1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 1.0f}},
        {{-1.0f,  1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}}
    };
    uint32_t indices[6] = {0, 1, 2, 0, 2, 3};
    ZeroMeshData data = {verts, 4, indices, 6};
    return zero_mesh_upload(&data);
}

static const char *get_quad_vert_shader(void) {
    return
        "#version 330 core\n"
        "layout(location = 0) in vec3 a_pos;\n"
        "layout(location = 2) in vec2 a_uv;\n"
        "out vec2 v_uv;\n"
        "void main() {\n"
        "    v_uv = a_uv;\n"
        "    gl_Position = vec4(a_pos.x, a_pos.y, 0.0, 1.0);\n"
        "}\n";
}

static const char *get_bright_filter_frag_shader(void) {
    return
        "#version 330 core\n"
        "in vec2 v_uv;\n"
        "uniform sampler2D u_hdr_buffer;\n"
        "uniform float u_threshold;\n"
        "out vec4 frag_color;\n"
        "void main() {\n"
        "    vec3 c = texture(u_hdr_buffer, v_uv).rgb;\n"
        "    float brightness = dot(c, vec3(0.2126, 0.7152, 0.0722));\n"
        "    if (brightness > u_threshold) {\n"
        "        frag_color = vec4(c, 1.0);\n"
        "    } else {\n"
        "        frag_color = vec4(0.0, 0.0, 0.0, 1.0);\n"
        "    }\n"
        "}\n";
}

static const char *get_blur_frag_shader(void) {
    return
        "#version 330 core\n"
        "in vec2 v_uv;\n"
        "uniform sampler2D u_image;\n"
        "uniform vec2 u_direction;\n"
        "out vec4 frag_color;\n"
        "void main() {\n"
        "    vec2 d = u_direction;\n"
        "    vec3 sum = texture(u_image, v_uv + vec2(-d.x, -d.y)).rgb\n"
        "             + texture(u_image, v_uv + vec2( d.x, -d.y)).rgb\n"
        "             + texture(u_image, v_uv + vec2( d.x,  d.y)).rgb\n"
        "             + texture(u_image, v_uv + vec2(-d.x,  d.y)).rgb;\n"
        "    frag_color = vec4(sum * 0.25, 1.0);\n"
        "}\n";
}

static const char *get_composite_frag_shader(void) {
    return
        "#version 330 core\n"
        "in vec2 v_uv;\n"
        "uniform sampler2D u_scene_hdr;\n"
        "uniform sampler2D u_bloom0;\n"
        "uniform sampler2D u_bloom1;\n"
        "uniform sampler2D u_bloom2;\n"
        "uniform float u_exposure;\n"
        "uniform float u_bloom_intensity;\n"
        "uniform float u_vignette;\n"
        "uniform float u_chromatic;\n"
        "uniform float u_speed_streaks;\n"
        "uniform float u_rain_intensity;\n"
        "uniform float u_time;\n"
        "uniform vec2 u_sun_screen_pos;\n"
        "uniform float u_god_rays_intensity;\n"
        "out vec4 frag_color;\n"
        "\n"
        "vec3 aces_filmic(vec3 x) {\n"
        "    float a = 2.51;\n"
        "    float b = 0.03;\n"
        "    float c = 2.43;\n"
        "    float d = 0.59;\n"
        "    float e = 0.14;\n"
        "    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);\n"
        "}\n"
        "\n"
        "void main() {\n"
        "    vec2 uv = v_uv;\n"
        "    vec2 dist_from_center = uv - vec2(0.5);\n"
        "    float dist_sq = dot(dist_from_center, dist_from_center);\n"
        "\n"
        "    // Screen-space wet camera lens droplets & rain streaks\n"
        "    if (u_rain_intensity > 0.001) {\n"
        "        vec2 r_uv = uv * vec2(32.0, 18.0);\n"
        "        r_uv.y += u_time * 5.2;\n"
        "        vec2 cell = fract(r_uv) - vec2(0.5);\n"
        "        float d = length(cell);\n"
        "        float drop = smoothstep(0.28, 0.04, d);\n"
        "        vec2 drop_offset = cell * drop * 0.035 * u_rain_intensity;\n"
        "        vec2 st_uv = uv * vec2(48.0, 3.0);\n"
        "        st_uv.y += u_time * 12.0;\n"
        "        float streak_tr = pow(clamp(sin(st_uv.x * 3.14159) * cos(st_uv.y * 6.28), 0.0, 1.0), 7.0);\n"
        "        drop_offset.y -= streak_tr * 0.025 * u_rain_intensity;\n"
        "        uv += drop_offset;\n"
        "        dist_from_center = uv - vec2(0.5);\n"
        "        dist_sq = dot(dist_from_center, dist_from_center);\n"
        "    }\n"
        "\n"
        "    // Chromatic aberration at screen periphery & radial speed motion blur\n"
        "    vec2 ca_offset = dist_from_center * (u_chromatic * 0.006 * dist_sq);\n"
        "    vec3 hdr_sample = vec3(0.0);\n"
        "    float blur_samples = (u_speed_streaks > 0.1) ? 5.0 : 1.0;\n"
        "    for (float s = 0.0; s < blur_samples; s += 1.0) {\n"
        "        vec2 smp_uv = uv - dist_from_center * ((s / blur_samples) * u_speed_streaks * 0.035);\n"
        "        float r = texture(u_scene_hdr, smp_uv + ca_offset).r;\n"
        "        float g = texture(u_scene_hdr, smp_uv).g;\n"
        "        float b = texture(u_scene_hdr, smp_uv - ca_offset).b;\n"
        "        hdr_sample += vec3(r, g, b);\n"
        "    }\n"
        "    vec3 hdr_color = hdr_sample / blur_samples;\n"
        "\n"
        "    // Multi-tier Bloom accumulation\n"
        "    vec3 bloom = texture(u_bloom0, uv).rgb * 0.70\n"
        "               + texture(u_bloom1, uv).rgb * 0.45\n"
        "               + texture(u_bloom2, uv).rgb * 0.25;\n"
        "    hdr_color += bloom * u_bloom_intensity;\n"
        "\n"
        "    // Volumetric Crepuscular God Rays (Screen-Space Sun Shafts)\n"
        "    if (u_god_rays_intensity > 0.001) {\n"
        "        float dither = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);\n"
        "        vec2 ray_delta = (u_sun_screen_pos - uv) * (0.35 / 32.0);\n"
        "        vec2 smp_p = uv + ray_delta * dither;\n"
        "        vec3 rays = vec3(0.0);\n"
        "        float decay = 1.0;\n"
        "        for (int r = 0; r < 32; ++r) {\n"
        "            smp_p += ray_delta;\n"
        "            vec3 occ_sample = texture(u_scene_hdr, smp_p).rgb;\n"
        "            float lum = dot(occ_sample, vec3(0.2126, 0.7152, 0.0722));\n"
        "            float beam = smoothstep(0.55, 1.25, lum);\n"
        "            rays += occ_sample * (beam * decay);\n"
        "            decay *= 0.94;\n"
        "        }\n"
        "        hdr_color += rays * (u_god_rays_intensity * 0.024) * vec3(1.08, 0.98, 0.85);\n"
        "    }\n"
        "\n"
        "    // Exposure compensation\n"
        "    hdr_color *= u_exposure;\n"
        "\n"
        "    // ACES Filmic Tone Mapping\n"
        "    vec3 ldr_color = aces_filmic(hdr_color);\n"
        "\n"
        "    // Cinematic Lens Vignette\n"
        "    float vignette = 1.0 - dist_sq * u_vignette;\n"
        "    vignette = clamp(vignette, 0.0, 1.0);\n"
        "    ldr_color *= vignette;\n"
        "\n"
        "    // High-speed radial nitro streaks & Anamorphic Lens Flare\n"
        "    if (u_speed_streaks > 0.001) {\n"
        "        float angle = atan(dist_from_center.y, dist_from_center.x);\n"
        "        float streak1 = sin(angle * 48.0);\n"
        "        float streak2 = sin(angle * 24.0);\n"
        "        float streak = clamp(streak1 * streak2, 0.0, 1.0);\n"
        "        streak = pow(streak, 4.0) * smoothstep(0.06, 0.35, dist_sq);\n"
        "        vec3 streak_col = (u_speed_streaks > 1.4) ? vec3(0.95, 0.25, 1.8) : vec3(0.35, 0.85, 1.0);\n"
        "        ldr_color += streak_col * (streak * u_speed_streaks * 1.8);\n"
        "        float flare_y = abs(dist_from_center.y);\n"
        "        float flare = exp(-flare_y * flare_y * 1200.0) * smoothstep(0.40, 0.0, abs(dist_from_center.x));\n"
        "        vec3 flare_col = (u_speed_streaks > 1.4) ? vec3(0.95, 0.25, 1.8) : vec3(0.35, 0.75, 1.5);\n"
        "        ldr_color += flare_col * (flare * u_speed_streaks * 0.45);\n"
        "        vec3 anamorphic = vec3(0.0);\n"
        "        float streak_w = 0.012 * u_speed_streaks;\n"
        "        for (int s = 1; s <= 16; ++s) {\n"
        "            float st = float(s) / 16.0;\n"
        "            vec2 off = vec2(st * streak_w, 0.0);\n"
        "            vec3 s_r = texture(u_scene_hdr, uv + off).rgb;\n"
        "            vec3 s_l = texture(u_scene_hdr, uv - off).rgb;\n"
        "            float lum_r = dot(s_r, vec3(0.2126, 0.7152, 0.0722));\n"
        "            float lum_l = dot(s_l, vec3(0.2126, 0.7152, 0.0722));\n"
        "            anamorphic += (s_r * max(lum_r - 0.85, 0.0) + s_l * max(lum_l - 0.85, 0.0)) * (1.0 - st);\n"
        "        }\n"
        "        ldr_color += vec3(0.45, 0.70, 1.0) * (anamorphic * 0.08);\n"
        "    }\n"
        "\n"
        "    // Cinematic Color Grading (Film Contrast & sRGB Gamma)\n"
        "    float luma = dot(ldr_color, vec3(0.2126, 0.7152, 0.0722));\n"
        "    ldr_color = mix(vec3(luma), ldr_color, 1.15);\n"
        "    ldr_color = clamp(ldr_color, 0.0, 1.0);\n"
        "    ldr_color = ldr_color * ldr_color * (3.0 - 2.0 * ldr_color);\n"
        "    ldr_color = pow(clamp(ldr_color, 0.0, 1.0), vec3(1.0 / 2.2));\n"
        "\n"
        "    frag_color = vec4(ldr_color, 1.0);\n"
        "}\n";
}

static void create_fbo_resources(ZeroHDRPipeline *pp, uint32_t width, uint32_t height) {
    pp->width = width;
    pp->height = height;

    /* 1. Main Scene HDR FBO */
    zgl.glGenFramebuffers(1, &pp->scene_fbo);
    zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->scene_fbo);

    glGenTextures(1, &pp->scene_color_tex);
    glBindTexture(GL_TEXTURE_2D, pp->scene_color_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, (GLsizei)width, (GLsizei)height, 0, GL_RGBA, GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    zgl.glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, pp->scene_color_tex, 0);

    glGenTextures(1, &pp->scene_depth_rbo);
    glBindTexture(GL_TEXTURE_2D, pp->scene_depth_rbo);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, (GLsizei)width, (GLsizei)height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    zgl.glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, pp->scene_depth_rbo, 0);

    /* 2. Bloom Pyramid FBOs */
    uint32_t bw = width / 2;
    uint32_t bh = height / 2;
    for (int i = 0; i < ZERO_BLOOM_MIP_LEVELS; ++i) {
        if (bw < 1) bw = 1;
        if (bh < 1) bh = 1;
        pp->bloom_w[i] = bw;
        pp->bloom_h[i] = bh;

        zgl.glGenFramebuffers(1, &pp->bloom_fbo[i]);
        zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->bloom_fbo[i]);

        glGenTextures(1, &pp->bloom_tex[i]);
        glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[i]);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, (GLsizei)bw, (GLsizei)bh, 0, GL_RGBA, GL_FLOAT, NULL);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        zgl.glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, pp->bloom_tex[i], 0);

        bw /= 2;
        bh /= 2;
    }

    zgl.glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

static void destroy_fbo_resources(ZeroHDRPipeline *pp) {
    if (pp->scene_fbo) {
        zgl.glDeleteFramebuffers(1, &pp->scene_fbo);
        glDeleteTextures(1, &pp->scene_color_tex);
        glDeleteTextures(1, &pp->scene_depth_rbo);
        pp->scene_fbo = 0;
    }
    for (int i = 0; i < ZERO_BLOOM_MIP_LEVELS; ++i) {
        if (pp->bloom_fbo[i]) {
            zgl.glDeleteFramebuffers(1, &pp->bloom_fbo[i]);
            glDeleteTextures(1, &pp->bloom_tex[i]);
            pp->bloom_fbo[i] = 0;
        }
    }
}

bool zero_postprocess_init(ZeroHDRPipeline *pp, uint32_t width, uint32_t height) {
    memset(pp, 0, sizeof(*pp));

    create_fbo_resources(pp, width, height);

    pp->fs_quad = create_fullscreen_quad();
    pp->bright_filter_shader = zero_shader_create(get_quad_vert_shader(), get_bright_filter_frag_shader());
    pp->blur_shader = zero_shader_create(get_quad_vert_shader(), get_blur_frag_shader());
    pp->composite_shader = zero_shader_create(get_quad_vert_shader(), get_composite_frag_shader());

    pp->is_initialized = true;
    return true;
}

void zero_postprocess_begin(ZeroHDRPipeline *pp) {
    if (!pp || !pp->is_initialized) return;
    zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->scene_fbo);
    glViewport(0, 0, (GLsizei)pp->width, (GLsizei)pp->height);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void zero_postprocess_end(void) {
    zgl.glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void zero_postprocess_render(ZeroHDRPipeline *pp, const ZeroPostProcessConfig *cfg) {
    if (!pp || !pp->is_initialized) return;

    glDisable(GL_DEPTH_TEST);

    /* Stage 1: Extract bright highlights into Bloom Level 0 */
    zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->bloom_fbo[0]);
    glViewport(0, 0, (GLsizei)pp->bloom_w[0], (GLsizei)pp->bloom_h[0]);
    zero_shader_bind(&pp->bright_filter_shader);
    zgl.glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, pp->scene_color_tex);
    if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->bright_filter_shader.program_id, "u_hdr_buffer"), 0);
    zero_shader_set_float(&pp->bright_filter_shader, "u_threshold", cfg->bloom_threshold);
    zero_mesh_draw(&pp->fs_quad);

    /* Stage 2: Downsample and 2-pass blur across Bloom pyramid */
    for (int i = 0; i < ZERO_BLOOM_MIP_LEVELS - 1; ++i) {
        int next_i = i + 1;
        if (next_i >= ZERO_BLOOM_MIP_LEVELS) break;

        /* Horizontal blur */
        zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->bloom_fbo[next_i]);
        glViewport(0, 0, (GLsizei)pp->bloom_w[next_i], (GLsizei)pp->bloom_h[next_i]);
        zero_shader_bind(&pp->blur_shader);
        zgl.glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[i]);
        if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->blur_shader.program_id, "u_image"), 0);
        if (zgl.glUniform2f) zgl.glUniform2f(zgl.glGetUniformLocation(pp->blur_shader.program_id, "u_direction"), 1.2f / (float)pp->bloom_w[next_i], 0.0f);
        zero_mesh_draw(&pp->fs_quad);

        /* Vertical blur back to level i */
        zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp->bloom_fbo[i]);
        glViewport(0, 0, (GLsizei)pp->bloom_w[i], (GLsizei)pp->bloom_h[i]);
        zgl.glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[next_i]);
        if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->blur_shader.program_id, "u_image"), 0);
        if (zgl.glUniform2f) zgl.glUniform2f(zgl.glGetUniformLocation(pp->blur_shader.program_id, "u_direction"), 0.0f, 1.2f / (float)pp->bloom_h[i]);
        zero_mesh_draw(&pp->fs_quad);
    }

    /* Stage 3: Composite HDR Scene + Bloom + ACES Tonemapping + Vignette onto backbuffer */
    zgl.glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, (GLsizei)pp->width, (GLsizei)pp->height);
    zero_shader_bind(&pp->composite_shader);

    zgl.glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, pp->scene_color_tex);
    if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->composite_shader.program_id, "u_scene_hdr"), 0);

    zgl.glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[0]);
    if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->composite_shader.program_id, "u_bloom0"), 1);

    zgl.glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[1]);
    if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->composite_shader.program_id, "u_bloom1"), 2);

    zgl.glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, pp->bloom_tex[2]);
    if (zgl.glUniform1i) zgl.glUniform1i(zgl.glGetUniformLocation(pp->composite_shader.program_id, "u_bloom2"), 3);

    zero_shader_set_float(&pp->composite_shader, "u_exposure", cfg->exposure);
    zero_shader_set_float(&pp->composite_shader, "u_bloom_intensity", cfg->bloom_intensity);
    zero_shader_set_float(&pp->composite_shader, "u_vignette", cfg->vignette_strength);
    zero_shader_set_float(&pp->composite_shader, "u_chromatic", cfg->chromatic_aberration);
    zero_shader_set_float(&pp->composite_shader, "u_speed_streaks", cfg->speed_streaks);
    zero_shader_set_float(&pp->composite_shader, "u_rain_intensity", cfg->rain_intensity);
    zero_shader_set_float(&pp->composite_shader, "u_time", cfg->time);
    if (zgl.glUniform2f) zgl.glUniform2f(zgl.glGetUniformLocation(pp->composite_shader.program_id, "u_sun_screen_pos"), cfg->sun_screen_pos.x, cfg->sun_screen_pos.y);
    zero_shader_set_float(&pp->composite_shader, "u_god_rays_intensity", cfg->god_rays_intensity);

    zero_mesh_draw(&pp->fs_quad);

    glEnable(GL_DEPTH_TEST);
}

void zero_postprocess_resize(ZeroHDRPipeline *pp, uint32_t width, uint32_t height) {
    if (!pp || !pp->is_initialized) return;
    if (pp->width == width && pp->height == height) return;
    destroy_fbo_resources(pp);
    create_fbo_resources(pp, width, height);
}

void zero_postprocess_destroy(ZeroHDRPipeline *pp) {
    if (!pp || !pp->is_initialized) return;
    destroy_fbo_resources(pp);
    zero_mesh_destroy(&pp->fs_quad);
    zero_shader_destroy(&pp->bright_filter_shader);
    zero_shader_destroy(&pp->blur_shader);
    zero_shader_destroy(&pp->composite_shader);
    pp->is_initialized = false;
}
