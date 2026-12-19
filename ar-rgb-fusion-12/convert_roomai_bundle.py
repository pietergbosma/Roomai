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
    n = len(frames)
    if n < 2:
        raise SystemExit("Need at least two captured frames.")

    # Fusion 18 keeps high-resolution RGB and native WebXR depth separately.
    # AHA-style arrays below are resampled to the native depth grid so RGB,
    # depth and per-frame depth intrinsics share one pixel coordinate system.
    records = []
    common_size = None
    for rec in frames:
        fid = int(rec["source_frame"])
        c = cam_by_id[fid]
        image = Image.open(root / rec["path"]).convert("RGB")
        dw, dh = map(int, rec.get("depth_size_wh", observations.get("size_wh", image.size)))
        raw = (root / rec["depth_path"]).read_bytes()
        if len(raw) != dw * dh * 4:
            raise ValueError(f"Bad native depth file size for frame {fid}: expected {dw*dh*4}, got {len(raw)}")
        depth = np.frombuffer(raw, dtype="<f4").reshape(dh, dw).astype(np.float32)
        Kraw = c.get("intrinsics_depth", c.get("intrinsics"))
        if Kraw is None:
            raise ValueError(f"Missing depth intrinsics for frame {fid}")
        K = np.asarray(Kraw, dtype=np.float32)
        c2w = np.asarray(c["c2w"], dtype=np.float32)
        if K.shape != (3, 3) or c2w.shape != (4, 4):
            raise ValueError(f"Invalid intrinsics or camera pose shape in frame {fid}")
        if common_size is None:
            common_size = (dw, dh)
        if common_size != (dw, dh):
            raise ValueError("Native depth dimensions vary between frames; split the capture or add per-frame resampling.")
        if image.size != (dw, dh):
            image = image.resize((dw, dh), Image.Resampling.BILINEAR)
        records.append((rec, c, np.asarray(image, dtype=np.uint8), depth, K, c2w))

    w, h = common_size
    rgb = np.zeros((n, h, w, 3), dtype=np.uint8)
    local = np.full((n, h, w, 3), np.nan, dtype=np.float32)
    world = np.full_like(local, np.nan)
    poses = np.zeros((n, 4, 4), dtype=np.float32)
    intrs = np.zeros((n, 3, 3), dtype=np.float32)
    times = np.zeros(n, dtype=np.float64)
    frame_ids = np.zeros(n, dtype=np.int64)
    valid_all = np.zeros((n, h, w), dtype=bool)
    edge_all = np.zeros((n, h, w), dtype=bool)
    rgb_source_sizes = []

    for slot, (rec, c, image, depth, K, c2w) in enumerate(records):
        fid = int(rec["source_frame"])
        rgb[slot] = image
        z = depth
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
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
        rgb_source_sizes.append(c.get("rgb_size_wh", list(image.shape[1::-1])))
        dz = np.full((h, w), np.inf, dtype=np.float32)
        dz[1:] = np.minimum(dz[1:], np.abs(z[1:] - z[:-1]))
        dz[:-1] = np.minimum(dz[:-1], np.abs(z[:-1] - z[1:]))
        dz[:, 1:] = np.minimum(dz[:, 1:], np.abs(z[:, 1:] - z[:, :-1]))
        dz[:, :-1] = np.minimum(dz[:, :-1], np.abs(z[:, :-1] - z[:, 1:]))
        edge_all[slot] = ok & (dz < 0.04)

    np.savez_compressed(out / "inputs.npz", rgb=rgb, frame_indices=frame_ids,
                        timestamps_seconds=times, rgb_source_sizes=np.asarray(rgb_source_sizes, dtype=np.int32))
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
    print(f"Prepared sensor bundle written to {out}")
    print(f"Frames: {n}; aligned grid: {w}x{h}; valid native depth observations: {len(vertices)}")
    print("RGB was downsampled only for aligned geometry arrays; original PNG frames remain untouched.")
    print("Depth confidence is a validity proxy, not a hardware confidence measurement.")

if __name__ == "__main__":
    main()
