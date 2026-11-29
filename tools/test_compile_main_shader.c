#include <stdio.h>
#include <stdlib.h>
#include "zero_core.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"

// Prototypes from demo_race_game.c:
// We can extract get_race_vert_shader and get_race_frag_shader directly or compile demo_race_game.c with -Dmain=disabled_main
#define main real_main
#include "../examples/demo_race_game.c"
#undef main

int main(void) {
    ZeroPlatformConfig cfg = { .title = "SHADER TEST", .width = 640, .height = 480, .headless = false };
    ZeroPlatformState platform;
    if (!zero_platform_init(&platform, &cfg)) {
        printf("Platform init failed\n");
        return 1;
    }
    zero_gl_load_core_profile();

    ZeroShader s = zero_shader_create(get_race_vert_shader(), get_race_frag_shader());
    printf("Main race shader valid: %d, program_id: %u\n", s.is_valid, s.program_id);

    zero_platform_shutdown(&platform);
    return s.is_valid ? 0 : 1;
}
