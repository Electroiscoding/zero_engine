#include <stdio.h>
#include "zero_core.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"
#include "zero_postprocess.h"

int main(void) {
    ZeroPlatformConfig cfg = { .title = "TEST", .width = 640, .height = 480, .headless = false };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }
    ZeroHDRPipeline pp;
    zero_postprocess_init(&pp, 640, 480);
    printf("bright_filter_shader is_valid: %d\n", pp.bright_filter_shader.is_valid);
    printf("blur_shader is_valid: %d\n", pp.blur_shader.is_valid);
    printf("composite_shader is_valid: %d\n", pp.composite_shader.is_valid);
    zero_postprocess_destroy(&pp);
    zero_platform_shutdown(&platform);
    return 0;
}
