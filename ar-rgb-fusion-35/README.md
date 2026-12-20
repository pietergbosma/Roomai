# RoomAI v35 — visible-surface cleanup

Separate Android WebXR test build based on v34. Metric WebXR depth remains ground truth.

Changes:
- Projects existing triangle centroids into each incoming native depth frame.
- When a triangle is visibly in front of measured geometry by more than 12 cm, records free-space evidence.
- Removes a triangle only after three such observations. Occluded triangles behind a nearer measured surface are retained.
- Raises the map cap to 80,000 triangles; existing geometry still updates when the cap is reached.
- Keeps v34 adaptive sampling and edge/discontinuity checks.

This is conservative visibility-based cleanup, not semantic object removal. It can still be affected by pose drift and noisy depth. No ICP, loop closure, or global pose optimization. Device validation required.
