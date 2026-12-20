# RoomAI Fusion 28

## Sparse octree-addressed fusion

v28 replaces the flat resolution-keyed point map with a sparse hierarchical leaf map. The four nested cell sizes are 5 mm, 10 mm, 20 mm and 40 mm. A measurement is stored at exactly one level; finer descendants block a coarse leaf in the same region, and a fine observation removes an overlapping coarse ancestor. This avoids keeping coarse and fine representatives in the same spatial cell.

The worker now packs the render snapshot into a transferable Float32Array buffer instead of structured-cloning a large nested JavaScript array. RGB readback is skipped while the worker is busy, avoiding unnecessary synchronous GPU readbacks for frames that would be discarded anyway.

Cleanup requires a camera movement of at least 3.5 cm or 5 degrees between evidence passes and three free-space confirmations. This is intentionally conservative.

## Limitations
- The structure is an octree-addressed sparse leaf map, not yet a full pointer-based node tree with parent aggregates.
- It stores surface samples as colored surfels/points; it does not yet create a watertight triangle mesh or connected planar patches.
- No ICP, pose graph, loop closure or drift correction.
- 5 mm is a storage cell size, not 5 mm sensor accuracy.
- Browser/device validation is still required on Android WebXR hardware.
