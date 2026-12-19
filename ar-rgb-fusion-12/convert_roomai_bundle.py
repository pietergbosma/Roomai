#!/usr/bin/env python3
"""Convert a RoomAI RGB-D capture ZIP/folder into an AHA-3D prepared bundle.

Requires: numpy, Pillow. Run from the extracted capture-pack directory:
  python convert_roomai_bundle.py --input . --out aha3d_bundle
"""
import argparse, json, struct
from pathlib import Path
import numpy as np
from PIL import Image

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, default=Path("."))
    ap.add_argument("--out", type=Path, default=Path("aha3d_bundle"))
    args = ap.parse_args()
    root, out = args.input.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    observations = json.loads((root / "observations.json").read_text())
    cameras = json.loads((root / "cameras.json").read_text())
    frames = observations["frames"]
    cam_by_id = {int(x["source_frame"]): x for x in cameras["frames"]}
    w, h = map(int, observations["size_wh"])
    n = len(frames)
    if n < 2:
        raise SystemExit("Need at least two captured frames.")
    rgb = np.zeros((n, h, w, 3), dtype=np.uint8)
    local = np.full((n, h, w, 3), np.nan, dtype=np.float32)
    world = np.full_like(local, np.nan)
    poses = np.zeros((n, 4, 4), dtype=np.float32)
    intrs = np.zeros((n, 3, 3), dtype=np.float32)
    times = np.zeros(n, dtype=np.float64)
    frame_ids = np.zeros(n, dtype=np.int64)
    valid_all = np.zeros((n, h, w), dtype=bool)
    edge_all = np.zeros((n, h, w), dtype=bool)

    for slot, rec in enumerate(frames):
        fid = int(rec["source_frame"])
        c = cam_by_id[fid]
        image = np.asarray(Image.open(root / rec["path"]).convert("RGB"), dtype=np.uint8)
        if image.shape[:2] != (h, w):
            raise ValueError(f"Unexpected image size in {rec['path']}: {image.shape}")
        rgb[slot] = image
        raw = (root / rec["depth_path"]).read_bytes()
        if len(raw) != w * h * 4:
            raise ValueError(f"Bad depth file size for frame {fid}")
        depth = np.frombuffer(raw, dtype="<f4").reshape(h, w).astype(np.float32)
        K = np.asarray(c["intrinsics"], dtype=np.float32)
        c2w = np.asarray(c["c2w"], dtype=np.float32)
        if K.shape != (3, 3) or c2w.shape != (4, 4):
            raise ValueError("Invalid intrinsics or camera pose shape")
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        z = depth
        ok = np.isfinite(z) & (z >= 0.2) & (z <= 8.0)
        x = (xx - K[0, 2]) * z / K[0, 0]
        y = (yy - K[1, 2]) * z / K[1, 1]
        cam_pts = np.stack((x, y, z), axis=-1)
        cam_pts[~ok] = np.nan
        hom = np.concatenate((cam_pts, np.ones((h, w, 1), dtype=np.float32)), axis=-1)
        world_pts = hom @ c2w.T
        local[slot] = cam_pts
        world[slot] = world_pts[..., :3]
        poses[slot], intrs[slot] = c2w, K
        times[slot] = float(rec.get("timestamp_seconds", slot))
        frame_ids[slot] = fid
        valid_all[slot] = ok
        # Conservative interior mask: valid pixels whose 4-neighbour depth
        # changes are all below 4 cm. This is a geometric edge heuristic.
        dz = np.full((h, w), np.inf, dtype=np.float32)
        dz[1:] = np.minimum(dz[1:], np.abs(z[1:] - z[:-1]))
        dz[:-1] = np.minimum(dz[:-1], np.abs(z[:-1] - z[1:]))
        dz[:, 1:] = np.minimum(dz[:, 1:], np.abs(z[:, 1:] - z[:, :-1]))
        dz[:, :-1] = np.minimum(dz[:, :-1], np.abs(z[:, :-1] - z[:, 1:]))
        edge_all[slot] = ok & (dz < 0.04)

    # AHA-3D dense input and prediction arrays.
    np.savez_compressed(out / "inputs.npz", rgb=rgb, frame_indices=frame_ids,
                        timestamps_seconds=times)
    # Confidence is a positive constant logit for valid sensor samples, not a
    # vendor-provided confidence score. Edge mask is derived from depth jumps.
    conf = np.where(valid_all, 4.0, 0.0).astype(np.float32)[..., None]
    np.savez_compressed(out / "predictions.npz", local_points=local, points=world,
                        camera_poses=poses, intrinsics=intrs, conf=conf,
                        non_edge=edge_all)

    slots, ys, xs = np.nonzero(valid_all)
    vertices = world[slots, ys, xs]
    colors = rgb[slots, ys, xs].astype(np.uint8)
    np.savez_compressed(out / "reference_samples.npz", vertices=vertices.astype(np.float32),
                        pixel_yx=np.stack((ys, xs), axis=1).astype(np.int32),
                        frame_slot=slots.astype(np.int32), frame_indices=frame_ids,
                        world_transform=np.eye(4, dtype=np.float32), colors=colors,
                        confidence=np.ones(len(vertices), dtype=np.float32),
                        non_edge=edge_all[slots, ys, xs],
                        measurement_valid=np.ones(len(vertices), dtype=bool))
    (out / "observations.json").write_text(json.dumps(observations, indent=2))
    (out / "cameras.json").write_text(json.dumps(cameras, indent=2))
    print(f"Prepared AHA-3D bundle written to {out}")
    print(f"Frames: {n}; resolution: {w}x{h}; valid depth observations: {len(vertices)}")
    print("Depth confidence is a validity proxy, not a hardware confidence measurement.")

if __name__ == "__main__":
    main()
