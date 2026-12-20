# RoomAI Fusion 32 — adaptive detail refinement

v32 builds on v31's persistent world-space surface map.

- Native WebXR depth samples are reconstructed into world space.
- Local triangle cell size adapts to distance: 1 native depth pixel under 1.25 m, 2 pixels from 1.25–2.5 m, and 4 pixels farther away.
- Existing patches remain in session memory; unobserved triangles are not expired.
- New finer observations can replace a coarser triangle in the same 1 cm spatial key. Coarser observations do not overwrite finer geometry.
- Similar-scale observations are temporally smoothed.
- Depth discontinuities remain open; no invented bridges between foreground and background.
- 60,000 triangle-record cap.

Limitations:
- This is adaptive sampling/refinement, not a fully conforming adaptive mesh. Different sampling levels can leave T-junctions or small holes at level boundaries.
- World-space pose drift remains; there is no ICP, loop closure, pose graph or global bundle adjustment.
- RGB color resolution remains limited by the captured RGB raster (currently 128×96 in the fusion path), even when geometry uses native depth samples.
- Session memory is not saved across reloads or new AR sessions. Android WebXR testing is required.
