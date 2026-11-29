#include <stdio.h>
#include "zero_memory.h"
#include "zero_obj.h"

int main(void) {
    zero_scratch_init(512 * 1024 * 1024);
    ZeroArena arena = zero_arena_create(1024 * 1024 * 1024);
    
    const char *files[] = {
        "assets/models/car_real.obj",
        "assets/models/car_chiron.obj",
        "assets/models/car_gt3rs.obj",
        "assets/models/car_jesko.obj",
        "assets/models/wheel_real.obj",
        "assets/models/optimus_real.obj",
        "assets/models/gantry_real.obj",
        "assets/models/track_terrain.obj",
        "assets/models/forest_leaves_real.obj",
        "assets/models/forest_trunk_real.obj"
    };

    for (int i = 0; i < 10; ++i) {
        size_t before_arena = arena.offset;
        ZeroMeshData m = zero_obj_parse_file(files[i], &arena);
        printf("[%d] %-35s -> verts: %7u, indices: %7u, arena bytes used: %zu MB (total: %zu MB)\n",
               i, files[i], m.vertex_count, m.index_count,
               (arena.offset - before_arena) / (1024 * 1024),
               arena.offset / (1024 * 1024));
        if (m.vertex_count > 0) {
            Vec3 min = m.vertices[0].pos;
            Vec3 max = m.vertices[0].pos;
            for (uint32_t j = 1; j < m.vertex_count; ++j) {
                Vec3 p = m.vertices[j].pos;
                if (p.x < min.x) min.x = p.x;
                if (p.y < min.y) min.y = p.y;
                if (p.z < min.z) min.z = p.z;
                if (p.x > max.x) max.x = p.x;
                if (p.y > max.y) max.y = p.y;
                if (p.z > max.z) max.z = p.z;
            }
            printf("     bounds: X:[%.2f, %.2f] Y:[%.2f, %.2f] Z:[%.2f, %.2f]\n",
                   min.x, max.x, min.y, max.y, min.z, max.z);
        } else {
            printf("     FAILED TO PARSE!\n");
        }
    }
    return 0;
}
