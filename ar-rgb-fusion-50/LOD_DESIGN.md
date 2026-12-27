# RoomAI v50 — Progressive mesh prototype

v50 is isolated from v49. It starts from the v49 metric TSDF/RGB-D pipeline, including its active mesh-cap guard, and builds its own Rust/WASM module.

## Implemented first stage

- The source TSDF remains metric at 2 cm voxel spacing.
- A separate **coarse 8 cm preview mesh** is extracted from the same TSDF on a 4-voxel lattice.
- Coarse extraction accepts supported voxels after one observation, so a provisional broad surface can appear before the fine mesh reaches its two-observation stability threshold.
- The coarse preview is refreshed every 10 worker depth frames and colorized in the worker.
- The coarse surface is rendered first with a small depth bias; the existing fine mesh is drawn afterward and wins where it has measured detail.
- The coarse preview has a 30,000-triangle budget and its own GPU buffer. It does not consume the fine mesh's 720,000-triangle cache.

## Next stages

1. Measure whether the coarse preview actually appears earlier and covers more room area than v49.
2. Add local coarse-patch retirement/replacement once the fine surface is stable in that same spatial region. Until then, the coarse layer is a fallback under the fine mesh, not a fully adaptive parent-child mesh.
3. Add a medium LOD only if the first stage proves useful.
4. Tune refinement around depth discontinuities and surface curvature without changing the metric TSDF source of truth.

## Validation gates

- Compare first visible coverage time, coarse/fine triangle counts, worker colorization time and GPU upload time against v49.
- Verify no obvious double surfaces, z-fighting or broad coarse triangles showing through detailed surfaces.
- Move between viewpoints and confirm coarse coverage persists while fine detail grows.
- Keep v49 and the approved v44 unchanged as fallbacks.

This is an experimental first LOD stage, not a completed adaptive mesh system. It must pass Rust/WASM and browser syntax checks before publication.
