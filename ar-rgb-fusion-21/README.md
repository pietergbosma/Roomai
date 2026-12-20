# RoomAI v21 — live depth-first TSDF integration

TSDF integration is now independent from RGB camera access, PNG encoding, and the 24-frame RGB-D export cap. Native WebXR depth is copied synchronously during the XR frame and sent with matching intrinsics and camera pose to the Rust/WASM worker. The RGB-D export remains optional and separate.

The worker skips frames while busy rather than accumulating an unbounded queue. Surface extraction is still sparse TSDF surface points, not a Marching Cubes mesh. This version does not yet include Gaussian Splatting training, global pose-graph optimization, or loop closure. Validate on Android before treating the output as metrically accurate.
