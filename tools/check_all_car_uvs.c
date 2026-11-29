#include <stdio.h>
#include "zero_memory.h"
#include "zero_obj.h"

void check_file(const char *path) {
    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(256 * 1024 * 1024);
    ZeroMeshData m = zero_obj_parse_file(path, &arena);
    printf("--- %s ---\n", path);
    printf("Verts: %u\n", m.vertex_count);
    if (m.vertex_count == 0) return;
    float min_u = 1e9, max_u = -1e9;
    for (uint32_t i = 0; i < m.vertex_count; ++i) {
        float u = m.vertices[i].uv.x;
        if (u < min_u) min_u = u;
        if (u > max_u) max_u = u;
    }
    printf("U range: [%.4f, %.4f]\n", min_u, max_u);
    zero_arena_destroy(&arena);
}

int main(void) {
    check_file("assets/models/car_real.obj");
    check_file("assets/models/car_chiron.obj");
    check_file("assets/models/car_gt3rs.obj");
    check_file("assets/models/car_jesko.obj");
    return 0;
}
