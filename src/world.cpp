#include "voxel.hpp"

#include <algorithm>
#include <limits>

namespace voxel {

int floor_div(int a, int b) {
    if (b == 0 || (a == std::numeric_limits<int>::min() && b == -1)) {
        return 0;
    }
    int q = a / b;
    int r = a % b;
    if (r != 0 && ((r < 0) != (b < 0))) {
        q--;
    }
    return q;
}

int floor_mod(int a, int b) {
    if (b == 0 || (a == std::numeric_limits<int>::min() && b == -1)) {
        return 0;
    }
    int r = a % b;
    if (r != 0 && ((r < 0) != (b < 0))) {
        r += b;
    }
    return r;
}

void VoxelWorld::set_block(int wx, int wy, int wz, BlockType bt) {
    ChunkCoord cc{floor_div(wx, CHUNK_SIZE), floor_div(wy, CHUNK_SIZE), floor_div(wz, CHUNK_SIZE)};
    if (bt == BlockType::Air && chunks_.find(cc) == chunks_.end()) {
        return;
    }
    int lx = floor_mod(wx, CHUNK_SIZE);
    int ly = floor_mod(wy, CHUNK_SIZE);
    int lz = floor_mod(wz, CHUNK_SIZE);
    chunks_[cc].set(lx, ly, lz, bt);
}

BlockType VoxelWorld::get_block(int wx, int wy, int wz) const {
    ChunkCoord cc{floor_div(wx, CHUNK_SIZE), floor_div(wy, CHUNK_SIZE), floor_div(wz, CHUNK_SIZE)};
    auto it = chunks_.find(cc);
    if (it == chunks_.end()) {
        return BlockType::Air;
    }
    return it->second.get(floor_mod(wx, CHUNK_SIZE), floor_mod(wy, CHUNK_SIZE), floor_mod(wz, CHUNK_SIZE));
}

bool VoxelWorld::break_block(int wx, int wy, int wz) {
    if (get_block(wx, wy, wz) == BlockType::Air) {
        return false;
    }
    set_block(wx, wy, wz, BlockType::Air);
    return true;
}

bool VoxelWorld::place_block(int wx, int wy, int wz, BlockType bt) {
    if (bt == BlockType::Air || get_block(wx, wy, wz) != BlockType::Air) {
        return false;
    }
    set_block(wx, wy, wz, bt);
    return true;
}

void VoxelWorld::generate_terrain(int min_cx, int max_cx, int min_cz, int max_cz) {
    for (int cz = min_cz; cz <= max_cz; cz++) {
        for (int cx = min_cx; cx <= max_cx; cx++) {
            for (int lz = 0; lz < CHUNK_SIZE; lz++) {
                for (int lx = 0; lx < CHUNK_SIZE; lx++) {
                    int wx = cx * CHUNK_SIZE + lx;
                    int wz = cz * CHUNK_SIZE + lz;
                    float wave = std::sin(static_cast<float>(wx) * 0.22f) * 2.0f +
                                 std::cos(static_cast<float>(wz) * 0.25f) * 2.0f;
                    int height = 6 + static_cast<int>(std::round(wave));
                    for (int wy = 0; wy <= height; wy++) {
                        BlockType bt = BlockType::Stone;
                        if (wy == height) {
                            bt = (height <= 4) ? BlockType::Sand : BlockType::Grass;
                        } else if (wy >= height - 2) {
                            bt = BlockType::Dirt;
                        }
                        set_block(wx, wy, wz, bt);
                    }
                }
            }
        }
    }
}

std::vector<Quad> VoxelWorld::build_world_mesh() const {
    std::vector<ChunkCoord> keys;
    keys.reserve(chunks_.size());
    for (const auto& [cc, _] : chunks_) {
        keys.push_back(cc);
    }
    std::sort(keys.begin(), keys.end(), [](const ChunkCoord& a, const ChunkCoord& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    });

    std::vector<Quad> all;
    for (const auto& cc : keys) {
        const auto& chunk = chunks_.at(cc);
        auto sub = greedy_mesh_chunk_in_world(*this, chunk, cc.x * CHUNK_SIZE, cc.y * CHUNK_SIZE, cc.z * CHUNK_SIZE);
        all.insert(all.end(), sub.begin(), sub.end());
    }
    return all;
}

RayHit VoxelWorld::raycast(Vec3f origin, Vec3f dir, float max_dist) const {
    if (dir.dot(dir) <= 1e-12f || max_dist < 0.0f) {
        return {};
    }
    Vec3f d = dir.normalized();
    int vx = static_cast<int>(std::floor(origin.x));
    int vy = static_cast<int>(std::floor(origin.y));
    int vz = static_cast<int>(std::floor(origin.z));

    int step_x = (d.x >= 0.0f) ? 1 : -1;
    int step_y = (d.y >= 0.0f) ? 1 : -1;
    int step_z = (d.z >= 0.0f) ? 1 : -1;

    auto init_t = [](float orig, float comp, int cell, int step) -> float {
        if (std::fabs(comp) < 1e-8f) {
            return 1e30f;
        }
        float bound = static_cast<float>(cell + (step > 0 ? 1 : 0));
        return (bound - orig) / comp;
    };

    float t_max_x = init_t(origin.x, d.x, vx, step_x);
    float t_max_y = init_t(origin.y, d.y, vy, step_y);
    float t_max_z = init_t(origin.z, d.z, vz, step_z);

    float t_delta_x = (std::fabs(d.x) > 1e-8f) ? std::fabs(1.0f / d.x) : 1e30f;
    float t_delta_y = (std::fabs(d.y) > 1e-8f) ? std::fabs(1.0f / d.y) : 1e30f;
    float t_delta_z = (std::fabs(d.z) > 1e-8f) ? std::fabs(1.0f / d.z) : 1e30f;

    int nx = 0, ny = 0, nz = 0;
    float dist = 0.0f;

    while (dist <= max_dist) {
        BlockType bt = get_block(vx, vy, vz);
        if (bt != BlockType::Air) {
            return {true, vx, vy, vz, nx, ny, nz, dist, bt};
        }
        if (t_max_x < t_max_y && t_max_x < t_max_z) {
            dist = t_max_x;
            t_max_x += t_delta_x;
            vx += step_x;
            nx = -step_x; ny = 0; nz = 0;
        } else if (t_max_y < t_max_z) {
            dist = t_max_y;
            t_max_y += t_delta_y;
            vy += step_y;
            nx = 0; ny = -step_y; nz = 0;
        } else {
            dist = t_max_z;
            t_max_z += t_delta_z;
            vz += step_z;
            nx = 0; ny = 0; nz = -step_z;
        }
    }
    return {};
}

}  // namespace voxel
