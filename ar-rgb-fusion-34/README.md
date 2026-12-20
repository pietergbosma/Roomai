# RoomAI v34 — distance-robust surface fusion

A separate Android WebXR test version. Keeps metric WebXR depth as ground truth and retains the persistent world-space surface map.

Changes from v33:
- Finer sampling retained to 1.5 m, medium sampling to 4 m, and less aggressive decimation beyond 4 m (3 native pixels instead of 4).
- Tightened optical-depth discontinuity rejection to `max(2.5 cm, 1.2% of range)`.
- Added world-space edge-length validation to reject elongated triangles caused by inconsistent neighboring depth samples.
- Does not fill missing depth or invent surfaces.

Limitations: no ICP, loop closure, pose graph, or global pose optimization. The mesh remains session-only and can show holes where depth is missing or rejected. RGB color resolution remains limited by the camera capture path.

This is a code-level experiment; real Android performance and range behavior must be validated on device.
