# RoomAI Fusion 29

## Temporal surface fusion

v29 builds on the sparse octree-addressed leaf map from v28. Local RGB-D triangles are now temporally fused instead of being replaced by the latest frame:

- A triangle is keyed by a quantized world-space centroid and a coarse surface-normal direction.
- The first observation is held as provisional; a triangle is rendered only after it is observed in at least two processed frames.
- Repeated observations smooth vertex positions and RGB values (78% previous estimate, 22% new measurement).
- A patch that is no longer observed is retained briefly to reduce flicker, then removed after 18 processed fusion frames.
- Triangle count is capped at 25,000. The worker reports stable and newly observed triangle counts separately.

The existing conservative free-space cleanup for point leaves remains unchanged. This version does not yet fuse mesh visibility/free-space evidence into deletion, nor perform global seam stitching.

## Limitations
- Local stable triangles are not a watertight globally fused mesh.
- Pose drift still moves new observations relative to old geometry; ICP/keyframes/loop closure are not included.
- 5 mm is a storage cell size, not a sensor-accuracy guarantee.
- Validation on Android WebXR hardware remains necessary.
