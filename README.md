# cpp-voxel-engine

A voxel world and greedy-meshing renderer written in pure C++20 STL. It manages `16x16x16` chunks with negative-coordinate Euclidean indexing, reduces face counts via 2D greedy quad merging with 4-level vertex ambient occlusion, performs fast 3D DDA voxel raycasting, and renders chunks using a perspective software Z-buffer rasterizer exporting `PPM` (`P6`) and ASCII views.

## Features

- `Chunk` (`16x16x16` `std::array`) with hidden-face culling and Mikola Lysenko style 2D greedy meshing
- 4-level vertex ambient occlusion (`0..3`) encoded per quad corner
- `VoxelWorld` supporting negative coordinates via Euclidean `floor_div`/`floor_mod`, procedural terrain, `break_block`, and `place_block`
- Amanatides-Woo 3D DDA fast voxel traversal returning exact hit voxel and face normal
- Perspective software Z-buffer rasterizer with vertex AO shading, PPM `P6`, and ASCII export

## Build and Test

```sh
make all
./build/voxel_engine render.ppm
make test
make sanitize
```

## License

MIT
