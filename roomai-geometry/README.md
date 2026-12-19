# RoomAI local geometry core

This crate is the first isolated Rust/WASM reconstruction module. It integrates metric depth maps into a sparse TSDF volume using per-frame intrinsics and an OpenCV-camera-to-world pose.

## Contract
- Depth: row-major `f32`, meters; invalid samples are NaN.
- Intrinsics: `fx, fy, cx, cy` in pixels for the exact depth raster.
- Pose: row-major 4x4 camera-to-world matrix in OpenCV camera axes (right, down, forward).
- TSDF: sparse hash map, projective signed distance, capped per-voxel weight.
- Export: `surface_points()` returns points near the zero crossing. This is not yet a triangle mesh and does not perform pose/ICP optimization.

## Build
Native tests: `cargo test`

WASM: `wasm-pack build roomai-geometry --target web --out-dir ../ar-rgb-fusion-18/wasm`

The GitHub Actions workflow builds the WASM package and runs native tests. The browser scanner is not yet wired to this module; that integration follows after the build artifact and coordinate contract are verified.
