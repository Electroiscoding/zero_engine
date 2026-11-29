#include <stdio.h>
#include "zero_core.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"
#include "zero_postprocess.h"

int main(void) {
    ZeroPlatformConfig cfg = { .title = "TEST FBO", .width = 1280, .height = 720, .headless = false };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }
    zero_gl_load_core_profile();

    ZeroHDRPipeline pp;
    zero_postprocess_init(&pp, 1280, 720);

    zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp.scene_fbo);
    GLenum status = zgl.glCheckFramebufferStatus(GL_FRAMEBUFFER);
    printf("scene_fbo status: 0x%x (GL_FRAMEBUFFER_COMPLETE=0x%x)\n", status, GL_FRAMEBUFFER_COMPLETE);

    for (int i = 0; i < ZERO_BLOOM_MIP_LEVELS; ++i) {
        zgl.glBindFramebuffer(GL_FRAMEBUFFER, pp.bloom_fbo[i]);
        GLenum b_status = zgl.glCheckFramebufferStatus(GL_FRAMEBUFFER);
        printf("bloom_fbo[%d] status: 0x%x\n", i, b_status);
    }

    zgl.glBindFramebuffer(GL_FRAMEBUFFER, 0);

    zero_postprocess_destroy(&pp);
    zero_platform_shutdown(&platform);
    return 0;
}
