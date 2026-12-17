#include "voxel.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    voxel::VoxelWorld world;
    world.generate_terrain(-1, 0, -1, 0);
    auto mesh = world.build_world_mesh();
    auto fb = voxel::rasterize_mesh(mesh, {-12.0f, 18.0f, -12.0f}, {0.0f, 4.0f, 0.0f}, 160, 96);

    if (argc >= 2) {
        auto ppm = fb.to_ppm_p6();
        std::ofstream out(argv[1], std::ios::binary);
        out.write(reinterpret_cast<const char*>(ppm.data()), static_cast<std::streamsize>(ppm.size()));
        std::cout << "Exported " << mesh.size() << " greedy quads to " << argv[1] << "\n";
    } else {
        std::cout << fb.to_ascii(4, 4);
    }
    return 0;
}
