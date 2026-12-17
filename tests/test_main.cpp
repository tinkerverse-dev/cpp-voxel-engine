#include "voxel.hpp"

#include <cassert>
#include <iostream>

static void test_greedy_meshing_exceeds_80_percent_and_ao() {
    voxel::Chunk flat;
    for (int z = 0; z < voxel::CHUNK_SIZE; z++) {
        for (int y = 0; y < 4; y++) {
            for (int x = 0; x < voxel::CHUNK_SIZE; x++) {
                flat.set(x, y, z, (y == 3) ? voxel::BlockType::Grass : voxel::BlockType::Stone);
            }
        }
    }
    size_t naive = voxel::count_naive_exposed_faces(flat);
    auto greedy = voxel::greedy_mesh_chunk(flat, 0, 0, 0);
    double reduction = 100.0 * (1.0 - static_cast<double>(greedy.size()) / static_cast<double>(naive));
    std::cout << "GREEDY_REDUCTION: naive=" << naive << " greedy=" << greedy.size()
              << " reduction=" << reduction << "%\n";
    assert(naive > 600U);
    assert(reduction > 80.0);

    assert(voxel::vertex_ao(false, false, false) == 3U);
    assert(voxel::vertex_ao(true, false, false) == 2U);
    assert(voxel::vertex_ao(true, true, false) == 0U);
}

static void test_negative_world_coords_edit_and_dda() {
    voxel::VoxelWorld world;
    world.set_block(-1, 5, -17, voxel::BlockType::Wood);
    assert(world.get_block(-1, 5, -17) == voxel::BlockType::Wood);
    assert(world.place_block(-1, 6, -17, voxel::BlockType::Grass));
    assert(!world.place_block(-1, 6, -17, voxel::BlockType::Dirt));

    auto hit = world.raycast({-1.0f, 10.5f, -16.5f}, {0.0f, -1.0f, 0.0f}, 20.0f);
    assert(hit.hit);
    assert(hit.vx == -1 && hit.vy == 6 && hit.vz == -17);
    assert(hit.ny == 1);

    assert(world.break_block(-1, 6, -17));
    assert(world.get_block(-1, 6, -17) == voxel::BlockType::Air);
}

static void test_rasterizer_ppm_and_ascii() {
    voxel::VoxelWorld world;
    world.generate_terrain(0, 0, 0, 0);
    auto mesh = world.build_world_mesh();
    auto fb = voxel::rasterize_mesh(mesh, {2.0f, 15.0f, 2.0f}, {8.0f, 5.0f, 8.0f}, 80, 48);
    auto ppm = fb.to_ppm_p6();
    assert(ppm.size() == 13U + 80U * 48U * 3U);
    assert(ppm[0] == 'P' && ppm[1] == '6');
    auto ascii = fb.to_ascii(4, 4);
    assert(!ascii.empty());
}

int main() {
    test_greedy_meshing_exceeds_80_percent_and_ao();
    test_negative_world_coords_edit_and_dda();
    test_rasterizer_ppm_and_ascii();
    std::cout << "cpp-voxel-engine: 3/3 suites passed\n";
    return 0;
}
