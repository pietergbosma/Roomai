# RoomAI Fusion 31 — persistent surface memory

v31 keeps v30's surface-first triangle representation but removes automatic expiry of unobserved triangles.

- Triangles are stored in world-space keys for the lifetime of the AR session.
- Looking away no longer deletes a previously observed patch.
- Re-observations update geometry and RGB with conservative temporal smoothing.
- A patch is rendered after two observations.
- Spatial keys use 3 cm bins and coarser normal bins to reduce duplicate patches caused by small pose/depth jitter.
- A hard cap of 60,000 triangle records bounds worker memory. Once full, existing records can still be updated, but new records are not added.
- The explicit clear control and starting a new AR session clear the map.

## Limitations
- Persistent memory does not solve camera pose drift. There is still no ICP, loop closure, pose graph, or global bundle adjustment.
- Coarser keys can merge nearby patches; test wall edges and furniture boundaries for unwanted smoothing.
- No semantic object tracking or reliable moving-object deletion is implemented.
- Android WebXR testing is required. This is a session-persistent surface map, not a saved/reloadable room model.
