#include "voxel.hpp"

namespace voxel {

Color3 block_color(BlockType bt) {
    switch (bt) {
        case BlockType::Grass: return {72, 168, 66};
        case BlockType::Dirt: return {134, 96, 67};
        case BlockType::Stone: return {128, 132, 138};
        case BlockType::Wood: return {150, 108, 62};
        case BlockType::Sand: return {218, 200, 140};
        case BlockType::Air: return {0, 0, 0};
    }
    return {0, 0, 0};
}

uint8_t vertex_ao(bool side1, bool side2, bool corner) {
    if (side1 && side2) {
        return 0U;
    }
    return static_cast<uint8_t>(3 - (static_cast<int>(side1) + static_cast<int>(side2) + static_cast<int>(corner)));
}

size_t count_naive_exposed_faces(const Chunk& chunk) {
    static constexpr int DIRS[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    size_t count = 0U;
    for (int z = 0; z < CHUNK_SIZE; z++) {
        for (int y = 0; y < CHUNK_SIZE; y++) {
            for (int x = 0; x < CHUNK_SIZE; x++) {
                if (!chunk.is_solid(x, y, z)) {
                    continue;
                }
                for (const auto& d : DIRS) {
                    if (!chunk.is_solid(x + d[0], y + d[1], z + d[2])) {
                        count++;
                    }
                }
            }
        }
    }
    return count;
}

namespace {

struct MaskCell {
    bool valid{false};
    BlockType block{BlockType::Air};
    std::array<uint8_t, 4> ao{};
    bool operator==(const MaskCell& o) const {
        return valid == o.valid && block == o.block && ao == o.ao;
    }
};

template <typename SolidFn>
uint8_t sample_ao(const SolidFn& is_solid_fn, const int pos[3], int u, int v, int su, int sv) {
    int p1[3] = {pos[0], pos[1], pos[2]};
    int p2[3] = {pos[0], pos[1], pos[2]};
    int pc[3] = {pos[0], pos[1], pos[2]};
    p1[u] += su;
    p2[v] += sv;
    pc[u] += su;
    pc[v] += sv;
    return vertex_ao(is_solid_fn(p1[0], p1[1], p1[2]),
                     is_solid_fn(p2[0], p2[1], p2[2]),
                     is_solid_fn(pc[0], pc[1], pc[2]));
}

template <typename SolidFn>
std::vector<Quad> greedy_mesh_impl(const Chunk& chunk, int ox, int oy, int oz, const SolidFn& is_solid_fn) {
    std::vector<Quad> quads;
    for (int d = 0; d < 3; d++) {
        int u = (d + 1) % 3;
        int v = (d + 2) % 3;
        for (int back = 0; back <= 1; back++) {
            int dir_sign = back ? -1 : 1;
            std::array<MaskCell, CHUNK_SIZE * CHUNK_SIZE> mask{};

            for (int slice = 0; slice < CHUNK_SIZE; slice++) {
                mask.fill(MaskCell{});
                for (int j = 0; j < CHUNK_SIZE; j++) {
                    for (int i = 0; i < CHUNK_SIZE; i++) {
                        int p[3] = {0, 0, 0};
                        p[d] = slice;
                        p[u] = i;
                        p[v] = j;
                        BlockType bt = chunk.get(p[0], p[1], p[2]);
                        if (bt == BlockType::Air) {
                            continue;
                        }
                        int n[3] = {p[0], p[1], p[2]};
                        n[d] += dir_sign;
                        if (is_solid_fn(n[0], n[1], n[2])) {
                            continue;
                        }
                        MaskCell cell;
                        cell.valid = true;
                        cell.block = bt;
                        cell.ao[0] = sample_ao(is_solid_fn, n, u, v, -1, -1);
                        cell.ao[1] = sample_ao(is_solid_fn, n, u, v, 1, -1);
                        cell.ao[2] = sample_ao(is_solid_fn, n, u, v, 1, 1);
                        cell.ao[3] = sample_ao(is_solid_fn, n, u, v, -1, 1);
                        mask[static_cast<size_t>(j * CHUNK_SIZE + i)] = cell;
                    }
                }

                for (int j = 0; j < CHUNK_SIZE; j++) {
                    int i = 0;
                    while (i < CHUNK_SIZE) {
                        const MaskCell c = mask[static_cast<size_t>(j * CHUNK_SIZE + i)];
                        if (!c.valid) {
                            i++;
                            continue;
                        }
                        int w = 1;
                        while (i + w < CHUNK_SIZE && mask[static_cast<size_t>(j * CHUNK_SIZE + i + w)] == c) {
                            w++;
                        }
                        int h = 1;
                        bool done = false;
                        while (j + h < CHUNK_SIZE && !done) {
                            for (int k = 0; k < w; k++) {
                                if (!(mask[static_cast<size_t>((j + h) * CHUNK_SIZE + i + k)] == c)) {
                                    done = true;
                                    break;
                                }
                            }
                            if (!done) {
                                h++;
                            }
                        }

                        float plane_d = static_cast<float>(slice + (back ? 0 : 1));
                        float base[3] = {0.0f, 0.0f, 0.0f};
                        base[d] = plane_d;
                        base[u] = static_cast<float>(i);
                        base[v] = static_cast<float>(j);

                        float du[3] = {0.0f, 0.0f, 0.0f};
                        float dv[3] = {0.0f, 0.0f, 0.0f};
                        du[u] = static_cast<float>(w);
                        dv[v] = static_cast<float>(h);

                        Vec3f p0{base[0] + ox, base[1] + oy, base[2] + oz};
                        Vec3f p1{base[0] + du[0] + ox, base[1] + du[1] + oy, base[2] + du[2] + oz};
                        Vec3f p2{base[0] + du[0] + dv[0] + ox, base[1] + du[1] + dv[1] + oy, base[2] + du[2] + dv[2] + oz};
                        Vec3f p3{base[0] + dv[0] + ox, base[1] + dv[1] + oy, base[2] + dv[2] + oz};

                        Vec3f norm{0.0f, 0.0f, 0.0f};
                        if (d == 0) norm.x = static_cast<float>(dir_sign);
                        if (d == 1) norm.y = static_cast<float>(dir_sign);
                        if (d == 2) norm.z = static_cast<float>(dir_sign);

                        Quad q;
                        if (back) {
                            q.corners = {p0, p3, p2, p1};
                            q.ao = {c.ao[0], c.ao[3], c.ao[2], c.ao[1]};
                        } else {
                            q.corners = {p0, p1, p2, p3};
                            q.ao = c.ao;
                        }
                        q.normal = norm;
                        q.block = c.block;
                        quads.push_back(q);

                        for (int yk = 0; yk < h; yk++) {
                            for (int xk = 0; xk < w; xk++) {
                                mask[static_cast<size_t>((j + yk) * CHUNK_SIZE + i + xk)].valid = false;
                            }
                        }
                        i += w;
                    }
                }
            }
        }
    }
    return quads;
}

}  // namespace

std::vector<Quad> greedy_mesh_chunk(const Chunk& chunk, int ox, int oy, int oz) {
    return greedy_mesh_impl(chunk, ox, oy, oz, [&chunk](int x, int y, int z) {
        return chunk.is_solid(x, y, z);
    });
}

std::vector<Quad> greedy_mesh_chunk_in_world(const VoxelWorld& world, const Chunk& chunk, int ox, int oy, int oz) {
    return greedy_mesh_impl(chunk, ox, oy, oz, [&world, &chunk, ox, oy, oz](int x, int y, int z) {
        if (x >= 0 && x < CHUNK_SIZE && y >= 0 && y < CHUNK_SIZE && z >= 0 && z < CHUNK_SIZE) {
            return chunk.is_solid(x, y, z);
        }
        return world.get_block(ox + x, oy + y, oz + z) != BlockType::Air;
    });
}

}  // namespace voxel
