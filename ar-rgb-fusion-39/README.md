# RoomAI v39 — TSDF full native-depth sampling

Isolated v38 TSDF experiment. The only reconstruction change is setting the TSDF integration stride to 1, processing every valid native WebXR depth sample rather than subsampling at roughly 1,800 rays per frame. The Rust TSDF, voxel size (2 cm), truncation band (6 cm), rendering, and other behavior are unchanged. This tests whether the banded point pattern in v38 is caused by depth-ray decimation. Output remains a blue TSDF point preview, not a connected mesh. No ICP, pose graph, loop closure, or RGB color fusion.
