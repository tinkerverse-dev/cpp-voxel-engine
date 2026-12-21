#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace voxel {

inline constexpr int CHUNK_SIZE = 16;
inline constexpr int CHUNK_VOLUME = CHUNK_SIZE * CHUNK_SIZE * CHUNK_SIZE;

enum class BlockType : uint8_t {
    Air = 0,
    Grass = 1,
    Dirt = 2,
    Stone = 3,
    Wood = 4,
    Sand = 5
};

inline constexpr uint8_t MAX_BLOCK_TYPE = static_cast<uint8_t>(BlockType::Sand);

struct Color3 {
    uint8_t r{0};
    uint8_t g{0};
    uint8_t b{0};
};

struct Vec3f {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    Vec3f operator+(const Vec3f& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3f operator-(const Vec3f& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3f operator*(float s) const { return {x * s, y * s, z * s}; }
    float dot(const Vec3f& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3f cross(const Vec3f& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    Vec3f normalized() const {
        float l = std::sqrt(dot(*this));
        return (l > 1e-6f) ? Vec3f{x / l, y / l, z / l} : Vec3f{0.0f, 0.0f, -1.0f};
    }
};

struct Quad {
    std::array<Vec3f, 4> corners;
    std::array<uint8_t, 4> ao{};
    Vec3f normal;
    BlockType block{BlockType::Air};
};

struct ChunkCoord {
    int x{0};
    int y{0};
    int z{0};
    bool operator==(const ChunkCoord& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct ChunkCoordHash {
    size_t operator()(const ChunkCoord& c) const noexcept {
        uint64_t h = static_cast<uint64_t>(c.x) * 73856093ULL;
        h ^= static_cast<uint64_t>(c.y) * 19349663ULL;
        h ^= static_cast<uint64_t>(c.z) * 83492791ULL;
        return static_cast<size_t>(h);
    }
};

class Chunk {
public:
    Chunk() { blocks_.fill(BlockType::Air); }

    BlockType get(int x, int y, int z) const {
        if (x < 0 || x >= CHUNK_SIZE || y < 0 || y >= CHUNK_SIZE || z < 0 || z >= CHUNK_SIZE) {
            return BlockType::Air;
        }
        return blocks_[static_cast<size_t>(x + (y * CHUNK_SIZE) + (z * CHUNK_SIZE * CHUNK_SIZE))];
    }

    void set(int x, int y, int z, BlockType bt) {
        if (x < 0 || x >= CHUNK_SIZE || y < 0 || y >= CHUNK_SIZE || z < 0 || z >= CHUNK_SIZE) {
            return;
        }
        blocks_[static_cast<size_t>(x + (y * CHUNK_SIZE) + (z * CHUNK_SIZE * CHUNK_SIZE))] = bt;
    }

    bool is_solid(int x, int y, int z) const { return get(x, y, z) != BlockType::Air; }

    std::array<uint8_t, CHUNK_VOLUME> serialize() const {
        std::array<uint8_t, CHUNK_VOLUME> out{};
        for (size_t i = 0U; i < static_cast<size_t>(CHUNK_VOLUME); i++) {
            out[i] = static_cast<uint8_t>(blocks_[i]);
        }
        return out;
    }

    bool deserialize(const uint8_t* data, size_t len) {
        if (data == nullptr || len != static_cast<size_t>(CHUNK_VOLUME)) {
            return false;
        }
        for (size_t i = 0U; i < len; i++) {
            if (data[i] > MAX_BLOCK_TYPE) {
                return false;
            }
        }
        for (size_t i = 0U; i < len; i++) {
            blocks_[i] = static_cast<BlockType>(data[i]);
        }
        return true;
    }

private:
    std::array<BlockType, CHUNK_VOLUME> blocks_;
};

int floor_div(int a, int b);
int floor_mod(int a, int b);
Color3 block_color(BlockType bt);
uint8_t vertex_ao(bool side1, bool side2, bool corner);

size_t count_naive_exposed_faces(const Chunk& chunk);
std::vector<Quad> greedy_mesh_chunk(const Chunk& chunk, int ox, int oy, int oz);

struct RayHit {
    bool hit{false};
    int vx{0}, vy{0}, vz{0};
    int nx{0}, ny{0}, nz{0};
    float distance{0.0f};
    BlockType block{BlockType::Air};
};

class VoxelWorld {
public:
    void set_block(int wx, int wy, int wz, BlockType bt);
    BlockType get_block(int wx, int wy, int wz) const;
    bool break_block(int wx, int wy, int wz);
    bool place_block(int wx, int wy, int wz, BlockType bt);
    void generate_terrain(int min_cx, int max_cx, int min_cz, int max_cz);
    std::vector<Quad> build_world_mesh() const;
    RayHit raycast(Vec3f origin, Vec3f dir, float max_dist) const;
    size_t chunk_count() const { return chunks_.size(); }

private:
    std::unordered_map<ChunkCoord, Chunk, ChunkCoordHash> chunks_;
};

std::vector<Quad> greedy_mesh_chunk_in_world(const VoxelWorld& world, const Chunk& chunk, int ox, int oy, int oz);

struct Framebuffer {
    int width{0};
    int height{0};
    std::vector<uint8_t> rgb;
    std::vector<uint8_t> to_ppm_p6() const;
    std::string to_ascii(int step_x = 4, int step_y = 4) const;
};

Framebuffer rasterize_mesh(const std::vector<Quad>& quads, Vec3f cam_pos, Vec3f look_at, int width, int height);

}  // namespace voxel
