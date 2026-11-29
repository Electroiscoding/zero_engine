#include "zero_core.h"
#include "zero_memory.h"
#include "zero_obj.h"
#include "zero_image.h"
#include <stdio.h>
#include <assert.h>

int main(void) {
    printf("=== TESTING REAL ASSET PIPELINE ===\n");

    ZeroArena arena = zero_arena_create(512 * 1024 * 1024);
    assert(arena.buffer != NULL);

    // 1. Test Car Model Loading
    printf("Loading assets/models/car_real.obj...\n");
    ZeroMeshData car_data = zero_obj_parse_file("assets/models/car_real.obj", &arena);
    printf("  Car Vertices: %u, Indices: %u\n", car_data.vertex_count, car_data.index_count);
    assert(car_data.vertex_count > 0);
    assert(car_data.index_count > 0);
    assert(car_data.vertices != NULL);
    assert(car_data.indices != NULL);

    // Verify sub-material distribution in UVs
    int mat_counts[10] = {0};
    for (uint32_t i = 0; i < car_data.vertex_count; ++i) {
        int mid = (int)(car_data.vertices[i].uv.x + 0.5f);
        if (mid >= 0 && mid < 10) {
            mat_counts[mid]++;
        }
    }
    printf("  Car Material Distribution:\n");
    for (int m = 0; m < 10; ++m) {
        printf("    Mat %d: %d vertices\n", m, mat_counts[m]);
    }
    assert(mat_counts[0] > 0); // Paint
    assert(mat_counts[1] > 0); // Glass
    assert(mat_counts[2] > 0); // Carbon
    assert(mat_counts[5] > 0); // Headlights
    assert(mat_counts[6] > 0); // Taillights

    // 2. Test Wheel Model Loading
    printf("Loading assets/models/wheel_real.obj...\n");
    ZeroMeshData wheel_data = zero_obj_parse_file("assets/models/wheel_real.obj", &arena);
    printf("  Wheel Vertices: %u, Indices: %u\n", wheel_data.vertex_count, wheel_data.index_count);
    assert(wheel_data.vertex_count > 0);
    assert(wheel_data.index_count > 0);

    int wheel_mat_counts[5] = {0};
    for (uint32_t i = 0; i < wheel_data.vertex_count; ++i) {
        int mid = (int)(wheel_data.vertices[i].uv.x + 0.5f);
        if (mid >= 0 && mid < 5) {
            wheel_mat_counts[mid]++;
        }
    }
    printf("  Wheel Material Distribution:\n");
    for (int m = 0; m < 5; ++m) {
        printf("    Mat %d: %d vertices\n", m, wheel_mat_counts[m]);
    }
    assert(wheel_mat_counts[0] > 0); // Tire
    assert(wheel_mat_counts[1] > 0); // Rim
    assert(wheel_mat_counts[2] > 0); // Rotor
    assert(wheel_mat_counts[3] > 0); // Caliper

    // 3. Test HDRI Sky Texture Loading
    printf("Loading assets/textures/sky/golden_gate_sky.tga...\n");
    ZeroImage sky_img = zero_image_load_tga_file("assets/textures/sky/golden_gate_sky.tga", &arena);
    printf("  Sky Dimensions: %ux%u, Channels: %u, Valid: %d\n",
           sky_img.width, sky_img.height, sky_img.channels, sky_img.is_valid);
    assert(sky_img.is_valid);
    assert(sky_img.width == 2048);
    assert(sky_img.height == 1024);
    assert(sky_img.channels == 3 || sky_img.channels == 4);
    assert(sky_img.pixels != NULL);

    // 4. Test Gantry Mesh and 2048x2048 PBR Texture
    printf("Loading assets/models/gantry_real.obj...\n");
    ZeroMeshData gantry_data = zero_obj_parse_file("assets/models/gantry_real.obj", &arena);
    printf("  Gantry Vertices: %u, Indices: %u\n", gantry_data.vertex_count, gantry_data.index_count);
    assert(gantry_data.vertex_count > 5000);
    assert(gantry_data.index_count > 5000);
    assert(gantry_data.vertices != NULL);
    assert(gantry_data.indices != NULL);

    printf("Loading assets/textures/gantry_real.tga...\n");
    ZeroImage gantry_img = zero_image_load_tga_file("assets/textures/gantry_real.tga", &arena);
    printf("  Gantry Texture: %ux%u, Channels: %u, Valid: %d\n",
           gantry_img.width, gantry_img.height, gantry_img.channels, gantry_img.is_valid);
    assert(gantry_img.is_valid);
    assert(gantry_img.width == 2048);
    assert(gantry_img.height == 2048);
    assert(gantry_img.channels == 3 || gantry_img.channels == 4);
    assert(gantry_img.pixels != NULL);

    // 5. Test Tesla Optimus Gen 3 Authentic Model
    printf("Loading assets/models/optimus_real.obj...\n");
    ZeroMeshData opt_data = zero_obj_parse_file("assets/models/optimus_real.obj", &arena);
    printf("  Optimus Vertices: %u, Indices: %u\n", opt_data.vertex_count, opt_data.index_count);
    assert(opt_data.vertex_count > 100000);
    assert(opt_data.index_count > 100000);
    assert(opt_data.vertices != NULL);
    assert(opt_data.indices != NULL);

    // 6. Test Authentic Alpine Pine Forest Assets (Leaves & Trunks)
    printf("Loading assets/models/forest_leaves_real.obj...\n");
    ZeroMeshData fl_data = zero_obj_parse_file("assets/models/forest_leaves_real.obj", &arena);
    printf("  Forest Leaves Vertices: %u, Indices: %u\n", fl_data.vertex_count, fl_data.index_count);
    assert(fl_data.vertex_count > 100000);
    assert(fl_data.index_count > 100000);

    printf("Loading assets/models/forest_trunk_real.obj...\n");
    ZeroMeshData ft_data = zero_obj_parse_file("assets/models/forest_trunk_real.obj", &arena);
    printf("  Forest Trunk Vertices: %u, Indices: %u\n", ft_data.vertex_count, ft_data.index_count);
    assert(ft_data.vertex_count > 5000);
    assert(ft_data.index_count > 5000);

    printf("Loading assets/textures/pine_leaves.tga...\n");
    ZeroImage pl_img = zero_image_load_tga_file("assets/textures/pine_leaves.tga", &arena);
    assert(pl_img.is_valid && pl_img.channels == 4);
    printf("  Pine Leaves Texture: %ux%u, Channels: %u\n", pl_img.width, pl_img.height, pl_img.channels);

    printf("Loading assets/textures/pine_bark.tga...\n");
    ZeroImage pb_img = zero_image_load_tga_file("assets/textures/pine_bark.tga", &arena);
    assert(pb_img.is_valid && pb_img.channels == 3);
    printf("  Pine Bark Texture: %ux%u, Channels: %u\n", pb_img.width, pb_img.height, pb_img.channels);

    zero_arena_destroy(&arena);
    printf("=== ALL REAL ASSET TESTS PASSED SUCCESSFULLY! ===\n");
    return 0;
}
