#!/usr/bin/env python3
"""Add /observations/qvel to existing ACT HDF5 episodes."""
from __future__ import annotations

import ctypes
import json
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


def qvel_from_qpos(qpos: np.ndarray, timestamps: np.ndarray) -> np.ndarray:
    qpos = np.asarray(qpos, dtype=np.float32)
    timestamps = np.asarray(timestamps, dtype=np.float64)
    qvel = np.zeros_like(qpos, dtype=np.float32)
    if qpos.shape[0] < 2:
        return qvel
    dt = np.diff(timestamps)
    dt = np.where(dt > 1e-6, dt, 1e-6)
    qvel[1:] = ((qpos[1:] - qpos[:-1]) / dt[:, None]).astype(np.float32)
    return qvel


def update_sidecar(path: str) -> None:
    sidecar = os.path.splitext(path)[0] + ".json"
    if not os.path.isfile(sidecar):
        return
    with open(sidecar, encoding="utf-8") as fp:
        meta = json.load(fp)
    meta["qvel_units"] = "arm rad/s, fingers m/s, finite difference of qpos"
    with open(sidecar, "w", encoding="utf-8") as fp:
        json.dump(meta, fp, indent=2, ensure_ascii=False)
        fp.write("\n")


def main() -> int:
    h5py = ensure_h5py()
    episode_dir = os.path.join(DATA_ROOT, "episodes")
    names = sorted(n for n in os.listdir(episode_dir) if n.endswith(".hdf5"))
    if not names:
        print(f"no hdf5 episodes in {episode_dir}")
        return 2
    updated = 0
    skipped = 0
    for name in names:
        path = os.path.join(episode_dir, name)
        with h5py.File(path, "r+") as root:
            qpos = root["/observations/qpos"][()]
            if "/timestamps" in root:
                timestamps = root["/timestamps"][()]
            else:
                fps = float(root.attrs.get("fps", 10.0))
                timestamps = np.arange(qpos.shape[0], dtype=np.float64) / fps
            qvel = qvel_from_qpos(qpos, timestamps)
            if qvel.shape != qpos.shape:
                print(f"FAIL {name}: qvel shape {qvel.shape} != qpos {qpos.shape}")
                return 1
            if "/observations/qvel" in root:
                del root["/observations/qvel"]
                skipped += 0
            root["observations"].create_dataset("qvel", data=qvel, dtype="float32")
        update_sidecar(path)
        updated += 1
        print(f"updated {name}: qvel {qvel.shape} max|v|={float(np.max(np.abs(qvel))):.4f}")
    print(f"done updated={updated} skipped={skipped}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
