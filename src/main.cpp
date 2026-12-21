#include "voxel.hpp"

#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string out_path;
    if (argc == 2) {
        std::string arg = argv[1];
        if (arg == "-h" || arg == "--help") {
            std::cout << "Usage: voxel_engine [output.ppm]\n";
            return 0;
        }
        if (!arg.empty() && arg[0] == '-') {
            std::cerr << "Unknown option: " << arg << "\n";
            return 1;
        }
        out_path = arg;
    } else if (argc > 2) {
        std::cerr << "Usage: voxel_engine [output.ppm]\n";
        return 1;
    }

    voxel::VoxelWorld world;
    world.generate_terrain(-1, 0, -1, 0);
    auto mesh = world.build_world_mesh();
    auto fb = voxel::rasterize_mesh(mesh, {-12.0f, 18.0f, -12.0f}, {0.0f, 4.0f, 0.0f}, 160, 96);

    if (!out_path.empty()) {
        auto ppm = fb.to_ppm_p6();
        std::ofstream out(out_path, std::ios::binary);
        if (!out) {
            std::cerr << "Failed to open output file: " << out_path << "\n";
            return 1;
        }
        out.write(reinterpret_cast<const char*>(ppm.data()), static_cast<std::streamsize>(ppm.size()));
        if (!out) {
            std::cerr << "Failed to write PPM data to: " << out_path << "\n";
            return 1;
        }
        std::cout << "Exported " << mesh.size() << " greedy quads to " << out_path << "\n";
    } else {
        std::cout << fb.to_ascii(4, 4);
    }
    return 0;
}
