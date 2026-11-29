#include <stdio.h>
#include "zero_core.h"
#include "zero_memory.h"
#include "zero_obj.h"

int main(void) {
    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);
    
    const char *models[] = {
        "assets/models/car_real.obj",
        "assets/models/wheel_real.obj",
        "assets/models/gantry_real.obj",
        "assets/models/track_terrain.obj",
        "assets/models/forest_leaves_real.obj",
        "assets/models/forest_trunk_real.obj",
        "assets/models/ramp_real.obj"
    };
    for (int i = 0; i < 7; ++i) {
        ZeroMeshData m = zero_obj_parse_file(models[i], &arena);
        printf("%s: verts=%u, indices=%u\n", models[i], m.vertex_count, m.index_count);
    }
    zero_arena_destroy(&arena);
    return 0;
}
