# RoomAI v50 — Progressive mesh prototype

This version is intentionally isolated from v49. It starts from the v49 TSDF/RGB-D pipeline, including the active 720,000-triangle cap guard, and gives v50 its own Rust/WASM build output.

## Reconstruction strategy

The v50 target is a coarse-to-fine surface representation:

1. **Coarse coverage:** represent broad, stable surfaces with a low triangle budget so floor, walls and large furniture surfaces appear quickly.
2. **Medium refinement:** replace coarse patches locally when new measurements show edges, curvature or depth variation.
3. **Fine refinement:** preserve sensor-supported detail at roughly 1–2 cm where the depth map provides enough evidence.
4. **Persistent spatial ownership:** a fine patch supersedes its coarse parent in the same world-space region; unrelated regions remain untouched.
5. **Metric source of truth:** the existing metric WebXR depth and TSDF remain authoritative. LOD changes rendering/mesh extraction, not measured depth or scale.

## Important implementation constraint

Do not simply decimate the final mesh globally. That would create holes and could erase edges. Coarse patches must be generated from locally consistent TSDF surface cells, and a coarse patch may only be replaced after the fine representation has sufficient observations. Free-space deletion and LOD replacement must be separate decisions.

## v50 validation gates

- Compare first visible room coverage time against v49.
- Compare triangle count, worker time and GPU upload time.
- Verify that close scans locally refine coarse surfaces rather than adding an overlapping second skin.
- Move between viewpoints and confirm previously scanned regions remain present and can still gain detail.
- Preserve v49 and v44 unchanged as fallbacks.

The initial commit is only the isolated v50 application/build scaffold. It is not yet a completed coarse-to-fine reconstruction implementation and must not be presented as such.
