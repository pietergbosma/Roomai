# RoomAI Fusion 37

## Sparse octree-addressed fusion and local surface patches

v37 replaces the flat resolution-keyed point map with a sparse hierarchical leaf map. The four nested cell sizes are 5 mm, 10 mm, 20 mm and 40 mm. A measurement is stored at exactly one level; finer descendants block a coarse leaf in the same region, and a fine observation removes an overlapping coarse ancestor. The hierarchy is sparse: unobserved cells remain unknown and are not filled with invented geometry.

The worker now packs the render snapshot into a transferable Float32Array buffer instead of structured-cloning a large nested JavaScript array. RGB readback is skipped while the worker is busy, avoiding unnecessary synchronous GPU readbacks for frames that would be discarded anyway.

### Local surface patches
Adjacent depth samples are connected into small RGB-colored triangles only when all four corner samples are valid and their depth spread is below a conservative threshold. This creates local connected surface patches on walls, floors and broad furniture surfaces. Triangles are rejected across strong depth discontinuities to reduce bridging between foreground objects and background surfaces. The patch set is capped at 25,000 triangles.

### Cleanup
Cleanup requires a camera movement of at least 3.5 cm or 5 degrees between evidence passes and three free-space confirmations. This is intentionally conservative.

## Limitations
- The structure is an octree-addressed sparse leaf map, not yet a full pointer-based node tree with parent aggregates.
- The triangle patches are local depth-grid surfaces, not a watertight globally fused mesh. Mesh-patch cleanup and cross-frame seam stitching are not yet implemented.
- No ICP, pose graph, loop closure or drift correction.
- 5 mm is a storage cell size, not 5 mm sensor accuracy.
- Browser/device validation is still required on Android WebXR hardware.


## Controlled v29 step
Only the worker sampling budget changes from v28: stride uses sqrt(width*height/10000) instead of /6500. Triangle keys, persistence, smoothing, expiry, depth filtering and cleanup remain identical to v28. This isolates the denser v29 sampling change.
