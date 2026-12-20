# RoomAI Fusion 38 — isolated Rust TSDF prototype

This is an isolated experiment cloned from the v28 capture and AR presentation path. It keeps WebXR depth as metric ground truth and sends native depth frames to the existing Rust/WASM sparse TSDF engine.

## What changes
- v28's RGB/octree fusion worker is not used for reconstruction in this experiment.
- Native WebXR depth is integrated into a sparse Rust TSDF volume (20 mm voxels, 60 mm truncation).
- The worker returns up to 45,000 near-zero-crossing voxel centres as a neutral-colour surface preview.
- Frames are processed with backpressure: one TSDF frame in flight.
- The clear action resets the TSDF volume.

## Important limitation
This is **TSDF surfel/point preview**, not Marching Cubes and not a watertight mesh. The current RoomAI Rust `TsdfVolume` exposes `surface_points()`, not mesh extraction. The next engineering step, if this experiment performs well, is to implement tested Marching Cubes extraction in Rust and compare it with v28. RGB colour is deliberately not painted onto TSDF points because the existing TSDF integration does not preserve per-voxel RGB association.

No ICP, pose graph, loop closure or drift correction is added. Test on the Samsung Android device is required.
