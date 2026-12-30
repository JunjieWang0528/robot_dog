#!/usr/bin/env python3
"""Verify Go2+D1 ACT HDF5 episodes and write preview PNGs."""
from __future__ import annotations

import ctypes
import os
import sys

import numpy as np

H5PY_PREFIX = os.path.expanduser("~/.local/opt/h5py/usr")
DATA_ROOT = os.environ.get("GO2_D1_ACT_DATA", "/home/wangjunjie/go2_d1_act_data")


def ensure_h5py():
    dist = os.path.join(H5PY_PREFIX, "lib", "python3", "dist-packages")
    libdir = os.path.join(H5PY_PREFIX, "lib", "x86_64-linux-gnu")
    if os.path.isdir(dist) and dist not in sys.path:
        sys.path.insert(0, dist)
    if os.path.isdir(libdir):
        for name in ("liblzf.so.1", "libhdf5_serial.so.103", "libhdf5_serial_hl.so.100"):
            path = os.path.join(libdir, name)
            if os.path.exists(path):
                ctypes.CDLL(path, mode=ctypes.RTLD_GLOBAL)
    import h5py
    return h5py


def image_stats(images: np.ndarray) -> dict:
    first = images[0].astype(np.int16)
    last = images[-1].astype(np.int16)
    mid = images[len(images) // 2].astype(np.int16)
    return {
        "shape": tuple(images.shape),
        "dtype": str(images.dtype),
        "mean": float(images.mean()),
        "std": float(images.std()),
        "first_last_mae": float(np.mean(np.abs(first - last))),
        "first_mid_mae": float(np.mean(np.abs(first - mid))),
        "nonzero_frames": int(np.sum(images.reshape(len(images), -1).max(axis=1) > 0)),
    }


def main() -> int:
    h5py = ensure_h5py()
    episode = os.path.join(DATA_ROOT, "episodes", "episode_000.hdf5")
    preview = os.path.join(DATA_ROOT, "preview")
    os.makedirs(preview, exist_ok=True)
    if not os.path.isfile(episode):
        print(f"MISSING {episode}")
        return 2

    with h5py.File(episode, "r") as root:
        print("keys:", list(root.keys()))
        print("obs keys:", list(root["observations"].keys()))
        print("image keys:", list(root["observations"]["images"].keys()))
        qpos = root["/observations/qpos"][()]
        qvel = root["/observations/qvel"][()]
        action = root["/action"][()]
        scene = root["/observations/images/scene"][()]
        front = root["/observations/images/front"][()]
        timestamps = root["/timestamps"][()] if "/timestamps" in root else None
        print("qpos", qpos.shape, qpos.dtype)
        print("qvel", qvel.shape, qvel.dtype)
        print("action", action.shape, action.dtype)
        print("scene", scene.shape, scene.dtype)
        print("front", front.shape, front.dtype)
        print("attrs", {k: root.attrs[k] for k in root.attrs})
        t = qpos.shape[0]
        assert action.shape[0] == t
        assert scene.shape[0] == t
        assert front.shape[0] == t
        assert qpos.shape == (t, 8)
        assert qvel.shape == (t, 8)
        assert action.shape == (t, 8)
        assert np.allclose(qvel[0], 0.0)
        assert scene.shape[1:] == (240, 320, 3)
        assert front.shape[1:] == (240, 320, 3)
        assert t >= 50, f"T={t} looks like snapshots, not a continuous episode"
        if timestamps is not None:
            dts = np.diff(timestamps)
            print("timestamps", timestamps.shape, timestamps.dtype)
            print("dt median/mean/min/max", float(np.median(dts)), float(np.mean(dts)), float(dts.min()), float(dts.max()))
            assert np.all(dts > 0), "timestamps are not strictly increasing"
        print("scene stats", image_stats(scene))
        print("front stats", image_stats(front))
        assert scene.std() > 1.0 and front.std() > 1.0
        mid = t // 2
        scene_delta = float(np.mean(np.abs(scene[0].astype(np.int16) - scene[mid].astype(np.int16))))
        front_delta = float(np.mean(np.abs(front[0].astype(np.int16) - front[mid].astype(np.int16))))
        print("scene mid-first mae", scene_delta, "front mid-first mae", front_delta)
        assert scene_delta > 0.4, "scene images do not change over the episode"
        assert front_delta > 0.4, "front images do not change over the episode"
        front_blank = int(np.sum(front.reshape(t, -1).std(axis=1) < 18.0))
        print("front blank frames", front_blank, "/", t)
        assert front_blank <= max(8, t // 10), "too many blank/frozen front-camera frames"
        qpos_delta = float(np.max(np.abs(qpos - qpos[0])))
        print("qpos max |t-first|", qpos_delta)
        assert qpos_delta > 0.2, "qpos barely changes during the episode"

    try:
        import cv2
        cv2.imwrite(os.path.join(preview, "episode_000_first_scene.png"), scene[0][:, :, ::-1])
        cv2.imwrite(os.path.join(preview, "episode_000_first_front.png"), front[0][:, :, ::-1])
        cv2.imwrite(os.path.join(preview, "episode_000_last_scene.png"), scene[-1][:, :, ::-1])
        cv2.imwrite(os.path.join(preview, "episode_000_last_front.png"), front[-1][:, :, ::-1])
    except Exception as exc:
        print("PNG save failed", exc)
        return 3
    print("preview written to", preview)
    return 0


if __name__ == "__main__":
    sys.exit(main())
