# RoomAI Fusion 30 — surface-first

v30 changes the persistent reconstruction representation from two parallel systems (voxel leaves + triangles) to a **surface-only** representation.

- Metric WebXR depth is the geometry source.
- Neighboring valid depth samples form small RGB-colored triangles.
- Triangles are keyed in world space and temporally smoothed (72% previous, 28% new).
- A patch is rendered after at least two observations.
- Unobserved patches expire after 12 processed fusion frames.
- Depth discontinuities are left open; the worker does not bridge likely foreground/background edges.
- The worker keeps no voxel leaves and returns an empty point buffer. Only the triangle surface mesh is rendered.

## Important limitations
- This is not yet a watertight mesh. It is a temporally fused collection of local surface patches.
- No global pose graph, ICP, loop closure, or drift correction is implemented.
- Surface quality is limited by real WebXR depth resolution and sensor noise. Upsampling RGB does not create additional depth measurements.
- The 12-frame expiry is a temporal persistence rule, not semantic object tracking. Moving objects may leave temporary ghost patches until expiry.
- Android WebXR device testing is required; this build has not been validated on every supported device.
