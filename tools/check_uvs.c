#include <stdio.h>
#include "zero_memory.h"
#include "zero_obj.h"

int main(void) {
    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(256 * 1024 * 1024);
    ZeroMeshData m = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    printf("Total verts: %u\n", m.vertex_count);
    float min_u = 1e9, max_u = -1e9, min_v = 1e9, max_v = -1e9;
    int histogram[15] = {0};
    int fractional_u = 0;
    for (uint32_t i = 0; i < m.vertex_count; ++i) {
        float u = m.vertices[i].uv.x;
        float v = m.vertices[i].uv.y;
        if (u < min_u) min_u = u;
        if (u > max_u) max_u = u;
        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;
        int bucket = (int)u;
        if (bucket >= 0 && bucket < 15) histogram[bucket]++;
        if (u - (int)u > 0.01f && u - (int)u < 0.99f) fractional_u++;
    }
    printf("U range: [%.4f, %.4f], V range: [%.4f, %.4f]\n", min_u, max_u, min_v, max_v);
    printf("Fractional U count: %d / %u\n", fractional_u, m.vertex_count);
    for (int i = 0; i < 15; ++i) {
        if (histogram[i] > 0) printf("  Bucket %d: %d\n", i, histogram[i]);
    }
    return 0;
}
