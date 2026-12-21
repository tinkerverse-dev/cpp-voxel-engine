#include "voxel.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace {

int g_tests_run = 0;

void require(bool cond, const char* expr, int line) {
    if (!cond) {
        std::cerr << "FAIL at line " << line << ": " << expr << "\n";
        std::exit(1);
    }
}

#define CHECK(cond) require((cond), #cond, __LINE__)

void test_chunk_bounds_and_serialization() {
    voxel::Chunk c;
    CHECK(c.get(-1, 0, 0) == voxel::BlockType::Air);
    CHECK(c.get(16, 0, 0) == voxel::BlockType::Air);
    CHECK(c.get(0, -1, 16) == voxel::BlockType::Air);

    // Out-of-bounds set must be ignored safely.
    c.set(-1, 0, 0, voxel::BlockType::Stone);
    c.set(16, 16, 16, voxel::BlockType::Wood);
    CHECK(voxel::count_naive_exposed_faces(c) == 0U);

    c.set(0, 0, 0, voxel::BlockType::Grass);
    c.set(15, 15, 15, voxel::BlockType::Sand);
    c.set(7, 8, 9, voxel::BlockType::Wood);
    CHECK(c.get(0, 0, 0) == voxel::BlockType::Grass);
    CHECK(c.get(15, 15, 15) == voxel::BlockType::Sand);
    CHECK(c.get(7, 8, 9) == voxel::BlockType::Wood);

    auto raw = c.serialize();
    CHECK(raw.size() == static_cast<size_t>(voxel::CHUNK_VOLUME));

    voxel::Chunk restored;
    CHECK(restored.deserialize(raw.data(), raw.size()));
    CHECK(restored.get(0, 0, 0) == voxel::BlockType::Grass);
    CHECK(restored.get(15, 15, 15) == voxel::BlockType::Sand);
    CHECK(restored.get(7, 8, 9) == voxel::BlockType::Wood);

    // Reject null, wrong length, and out-of-range block IDs without mutating existing chunk.
    CHECK(!restored.deserialize(nullptr, raw.size()));
    CHECK(!restored.deserialize(raw.data(), raw.size() - 1U));
    raw[10] = 250U;
    CHECK(!restored.deserialize(raw.data(), raw.size()));
    CHECK(restored.get(7, 8, 9) == voxel::BlockType::Wood);
}

void test_greedy_meshing_reduction_ratio() {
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
    std::cout << "    GREEDY_REDUCTION: naive=" << naive << " greedy=" << greedy.size()
              << " reduction=" << reduction << "%\n";
    CHECK(naive == 768U);
    CHECK(greedy.size() == 10U);
    CHECK(reduction > 98.0);

    // Alternating checkerboard layer cannot merge adjacent distinct blocks.
    voxel::Chunk checker;
    for (int z = 0; z < 4; z++) {
        for (int x = 0; x < 4; x++) {
            checker.set(x, 0, z, ((x + z) % 2 == 0) ? voxel::BlockType::Stone : voxel::BlockType::Wood);
        }
    }
    auto cquads = voxel::greedy_mesh_chunk(checker, 0, 0, 0);
    CHECK(cquads.size() == voxel::count_naive_exposed_faces(checker));
}

void test_greedy_meshing_winding_all_6_faces() {
    voxel::Chunk single;
    single.set(5, 6, 7, voxel::BlockType::Dirt);
    auto quads = voxel::greedy_mesh_chunk(single, 10, -20, 30);
    CHECK(quads.size() == 6U);

    std::set<std::tuple<int, int, int>> seen_normals;
    for (const auto& q : quads) {
        CHECK(q.block == voxel::BlockType::Dirt);
        int nx = static_cast<int>(std::round(q.normal.x));
        int ny = static_cast<int>(std::round(q.normal.y));
        int nz = static_cast<int>(std::round(q.normal.z));
        seen_normals.insert({nx, ny, nz});

        // Winding order check: (c1 - c0) x (c3 - c0) must align with outward normal and have unit area.
        voxel::Vec3f e1 = q.corners[1] - q.corners[0];
        voxel::Vec3f e2 = q.corners[3] - q.corners[0];
        voxel::Vec3f face_cross = e1.cross(e2);
        CHECK(std::fabs(face_cross.dot(q.normal) - 1.0f) < 1e-4f);
        // All 4 AO corners on isolated block must be fully unoccluded (level 3).
        for (uint8_t lvl : q.ao) {
            CHECK(lvl == 3U);
        }
    }
    CHECK(seen_normals.size() == 6U);
}

void test_vertex_ao_all_4_levels_and_mesh_corners() {
    CHECK(voxel::vertex_ao(false, false, false) == 3U);
    CHECK(voxel::vertex_ao(true, false, false) == 2U);
    CHECK(voxel::vertex_ao(false, true, false) == 2U);
    CHECK(voxel::vertex_ao(false, false, true) == 2U);
    CHECK(voxel::vertex_ao(true, false, true) == 1U);
    CHECK(voxel::vertex_ao(false, true, true) == 1U);
    CHECK(voxel::vertex_ao(true, true, false) == 0U);
    CHECK(voxel::vertex_ao(true, true, true) == 0U);

    // Build floor voxel at (4, 1, 4) with two adjacent raised wall voxels at (5, 2, 4) and (4, 2, 5).
    voxel::Chunk c;
    c.set(4, 1, 4, voxel::BlockType::Stone);
    c.set(5, 2, 4, voxel::BlockType::Stone);
    c.set(4, 2, 5, voxel::BlockType::Stone);
    auto quads = voxel::greedy_mesh_chunk(c, 0, 0, 0);

    bool found_occluded_top = false;
    for (const auto& q : quads) {
        if (q.normal.y > 0.5f && std::fabs(q.corners[0].y - 2.0f) < 1e-4f) {
            uint8_t min_ao = 3U;
            uint8_t max_ao = 0U;
            for (uint8_t v : q.ao) {
                if (v < min_ao) min_ao = v;
                if (v > max_ao) max_ao = v;
            }
            CHECK(min_ao == 0U);  // both side1 & side2 solid -> AO level 0
            CHECK(max_ao == 3U);  // opposite open corner -> AO level 3
            found_occluded_top = true;
        }
    }
    CHECK(found_occluded_top);
}

void test_euclidean_divmod_and_negative_world_coords() {
    CHECK(voxel::floor_div(0, 16) == 0 && voxel::floor_mod(0, 16) == 0);
    CHECK(voxel::floor_div(15, 16) == 0 && voxel::floor_mod(15, 16) == 15);
    CHECK(voxel::floor_div(16, 16) == 1 && voxel::floor_mod(16, 16) == 0);
    CHECK(voxel::floor_div(-1, 16) == -1 && voxel::floor_mod(-1, 16) == 15);
    CHECK(voxel::floor_div(-16, 16) == -1 && voxel::floor_mod(-16, 16) == 0);
    CHECK(voxel::floor_div(-17, 16) == -2 && voxel::floor_mod(-17, 16) == 15);
    CHECK(voxel::floor_div(5, 0) == 0 && voxel::floor_mod(5, 0) == 0);
    // Floor-division identity q * b + r == a must hold for negative divisors as well.
    for (int a : {-17, -5, -1, 0, 1, 5, 17}) {
        for (int b : {-16, -3, 3, 16}) {
            int q = voxel::floor_div(a, b);
            int r = voxel::floor_mod(a, b);
            CHECK(q * b + r == a);
            if (b > 0) CHECK(r >= 0 && r < b);
            else CHECK(r <= 0 && r > b);
        }
    }

    voxel::VoxelWorld world;
    // Setting Air at an unallocated coordinate must not allocate an empty chunk.
    world.set_block(100, 0, -100, voxel::BlockType::Air);
    CHECK(world.chunk_count() == 0U);
    world.set_block(-1, 5, -17, voxel::BlockType::Wood);
    CHECK(world.get_block(-1, 5, -17) == voxel::BlockType::Wood);
    CHECK(world.place_block(-1, 6, -17, voxel::BlockType::Grass));
    CHECK(!world.place_block(-1, 6, -17, voxel::BlockType::Dirt));
    CHECK(!world.place_block(-1, 7, -17, voxel::BlockType::Air));
    CHECK(world.break_block(-1, 6, -17));
    CHECK(!world.break_block(-1, 6, -17));
    CHECK(world.get_block(-1, 6, -17) == voxel::BlockType::Air);
}

void test_cross_chunk_boundary_culling_and_updates() {
    voxel::VoxelWorld world;
    // Two touching blocks across chunk boundary x = -1 (chunk -1) and x = 0 (chunk 0).
    world.set_block(-1, 5, 0, voxel::BlockType::Stone);
    world.set_block(0, 5, 0, voxel::BlockType::Stone);
    CHECK(world.chunk_count() == 2U);

    auto mesh = world.build_world_mesh();
    // Each chunk emits 5 faces (the touching x=0 seam faces are culled) -> 10 quads total.
    CHECK(mesh.size() == 10U);
    for (const auto& q : mesh) {
        bool is_seam_face = (std::fabs(q.corners[0].x) < 1e-4f) && (std::fabs(q.normal.x) > 0.5f);
        CHECK(!is_seam_face);
    }

    // Breaking block at (0,5,0) exposes the +X face on (-1,5,0) -> 6 quads total.
    CHECK(world.break_block(0, 5, 0));
    auto mesh_after = world.build_world_mesh();
    CHECK(mesh_after.size() == 6U);
}

void test_3d_dda_axis_aligned_and_negative_directions() {
    voxel::VoxelWorld world;
    world.set_block(-3, 2, -5, voxel::BlockType::Wood);

    struct Probe {
        voxel::Vec3f orig;
        voxel::Vec3f dir;
        int ex, ey, ez;
    };
    std::vector<Probe> probes = {
        {{-7.5f, 2.5f, -4.5f}, {1.0f, 0.0f, 0.0f}, -1, 0, 0},
        {{1.5f, 2.5f, -4.5f}, {-1.0f, 0.0f, 0.0f}, 1, 0, 0},
        {{-2.5f, -2.5f, -4.5f}, {0.0f, 1.0f, 0.0f}, 0, -1, 0},
        {{-2.5f, 7.5f, -4.5f}, {0.0f, -1.0f, 0.0f}, 0, 1, 0},
        {{-2.5f, 2.5f, -9.5f}, {0.0f, 0.0f, 1.0f}, 0, 0, -1},
        {{-2.5f, 2.5f, 0.5f}, {0.0f, 0.0f, -1.0f}, 0, 0, 1},
    };
    for (const auto& p : probes) {
        auto hit = world.raycast(p.orig, p.dir, 15.0f);
        CHECK(hit.hit);
        CHECK(hit.vx == -3 && hit.vy == 2 && hit.vz == -5);
        CHECK(hit.nx == p.ex && hit.ny == p.ey && hit.nz == p.ez);
        CHECK(hit.block == voxel::BlockType::Wood);
        CHECK(hit.distance > 2.0f && hit.distance < 6.0f);
    }

    // Diagonal negative ray hitting (-3, 2, -5).
    auto diag = world.raycast({0.5f, 5.5f, -1.5f}, {-1.0f, -1.0f, -1.0f}, 12.0f);
    CHECK(diag.hit && diag.vx == -3 && diag.vy == 2 && diag.vz == -5);

    // Distance cutoff miss, zero-direction miss, negative max_dist miss.
    CHECK(!world.raycast({-7.5f, 2.5f, -4.5f}, {1.0f, 0.0f, 0.0f}, 2.0f).hit);
    CHECK(!world.raycast({-7.5f, 2.5f, -4.5f}, {0.0f, 0.0f, 0.0f}, 20.0f).hit);
    CHECK(!world.raycast({-7.5f, 2.5f, -4.5f}, {1.0f, 0.0f, 0.0f}, -1.0f).hit);
}

void test_rasterizer_zbuffer_ppm_and_ascii() {
    // Near Grass quad at z=4 must occlude far Sand quad at z=8 regardless of draw order.
    voxel::Quad far_q;
    far_q.corners = {{{-2.0f, -2.0f, 8.0f}, {2.0f, -2.0f, 8.0f}, {2.0f, 2.0f, 8.0f}, {-2.0f, 2.0f, 8.0f}}};
    far_q.ao = {3U, 3U, 3U, 3U};
    far_q.normal = {0.0f, 0.0f, -1.0f};
    far_q.block = voxel::BlockType::Sand;

    voxel::Quad near_q = far_q;
    for (auto& pt : near_q.corners) pt.z = 4.0f;
    near_q.block = voxel::BlockType::Grass;

    // Draw near first, then far; Z-buffer must keep near (Grass: G > R).
    auto fb_z = voxel::rasterize_mesh({near_q, far_q}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 10.0f}, 32, 32);
    size_t mid = (16U * 32U + 16U) * 3U;
    CHECK(fb_z.rgb[mid + 1U] > fb_z.rgb[mid]);  // Grass green dominates red

    // Terrain render + PPM P6 + ASCII + vertical look-down + 0x0 safety.
    voxel::VoxelWorld world;
    world.generate_terrain(0, 0, 0, 0);
    auto mesh = world.build_world_mesh();
    auto fb = voxel::rasterize_mesh(mesh, {2.0f, 15.0f, 2.0f}, {8.0f, 5.0f, 8.0f}, 80, 48);
    auto ppm = fb.to_ppm_p6();
    CHECK(ppm.size() == 13U + 80U * 48U * 3U);
    CHECK(ppm[0] == 'P' && ppm[1] == '6');
    CHECK(!fb.to_ascii(4, 4).empty());

    auto fb_down = voxel::rasterize_mesh(mesh, {8.0f, 25.0f, 8.0f}, {8.0f, 0.0f, 8.0f}, 32, 24);
    CHECK(fb_down.rgb.size() == 32U * 24U * 3U);

    auto fb_zero = voxel::rasterize_mesh(mesh, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, 0, 0);
    CHECK(fb_zero.rgb.empty() && fb_zero.to_ppm_p6().empty() && fb_zero.to_ascii().empty());
}

#define RUN_TEST(fn)                                       \
    do {                                                   \
        fn();                                              \
        g_tests_run++;                                     \
        std::cout << "  [PASS] " << #fn << "\n";           \
    } while (false)

}  // namespace

int main() {
    RUN_TEST(test_chunk_bounds_and_serialization);
    RUN_TEST(test_greedy_meshing_reduction_ratio);
    RUN_TEST(test_greedy_meshing_winding_all_6_faces);
    RUN_TEST(test_vertex_ao_all_4_levels_and_mesh_corners);
    RUN_TEST(test_euclidean_divmod_and_negative_world_coords);
    RUN_TEST(test_cross_chunk_boundary_culling_and_updates);
    RUN_TEST(test_3d_dda_axis_aligned_and_negative_directions);
    RUN_TEST(test_rasterizer_zbuffer_ppm_and_ascii);
    std::cout << "cpp-voxel-engine: " << g_tests_run << "/" << g_tests_run << " tests passed\n";
    return 0;
}
