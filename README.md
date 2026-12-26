# cpp-voxel-engine

[![CI](https://github.com/tinkerverse-dev/cpp-voxel-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/tinkerverse-dev/cpp-voxel-engine/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A pure C++20 STL voxel world, greedy mesher, 3D DDA raycaster, and perspective software Z-buffer rasterizer. It stores `16x16x16` chunks with negative-coordinate Euclidean indexing, culls hidden faces across chunk seams, merges coplanar quads with 4-level vertex ambient occlusion, and renders `PPM` (`P6`) and ASCII frames with zero external dependencies.

## Architecture

```text
  VoxelWorld (negative-coord Euclidean floor_div / floor_mod)
           |
           +--> 3D DDA Raycast (Amanatides-Woo) -> RayHit (voxel + face normal)
           |
           v
  Chunk 16x16x16 (4096B serialize/deserialize)
           |
           v
  Greedy Mesher (6 face directions, cross-chunk culling + 4-level vertex AO)
           |
           v
  Software Z-Buffer Rasterizer (barycentric depth + AO + directional sun)
           |
           +--> Framebuffer::to_ppm_p6()
           +--> Framebuffer::to_ascii()
```

## Module Layout

- `include/voxel.hpp`: `Chunk`, `VoxelWorld`, `Quad`, `RayHit`, `Framebuffer`, and meshing/rasterizer APIs
- `src/world.cpp`: Euclidean `floor_div`/`floor_mod`, chunk storage, procedural terrain, deterministic world mesh assembly, and 3D DDA raycasting
- `src/mesher.cpp`: hidden-face culling, 2D slice greedy quad merging, cross-chunk boundary culling, and 4-level vertex AO
- `src/rasterizer.cpp`: backface-culled perspective projection, Z-buffer triangle rasterization, PPM `P6`, and ASCII export
- `src/main.cpp`: CLI demo binary exporting `PPM` or printing an ASCII preview
- `tests/test_main.cpp`: 8 granular unit tests covering chunk serialization, greedy reduction, face winding, AO corners, cross-chunk updates, 3D DDA, and Z-buffer occlusion

## Build, Run, and Test

```sh
make all
./build/voxel_engine render.ppm
./build/voxel_engine
make test
make sanitize
```

Sample output:

```text
Exported 1400 greedy quads to render.ppm
```

## Design Trade-offs

- **Software Z-buffer rasterizer instead of OpenGL/Vulkan**: targeting `PPM` and ASCII output keeps the build dependency-free and testable under ASan/UBSan on headless CI runners, at the cost of interactive frame rates.
- **Per-world deterministic chunk sorting**: sorting `ChunkCoord` keys before meshing ensures identical quad ordering across standard libraries (`libc++` vs `libstdc++`).
- **Simple perspective clipping**: quads with any vertex behind the near plane (`z <= 0.15`) are skipped rather than clipped against the frustum, keeping the rasterizer concise.

## License

MIT
