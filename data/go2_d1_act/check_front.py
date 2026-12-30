#!/usr/bin/env python3
"""Per-episode front-camera liveness checker.

For each episode HDF5, reports:
  T                    number of stored frames
  last_change          index of the last frame that differs from its predecessor
  frozen_tail          number of trailing frames identical to their predecessor
  mid_last_diff        mean abs diff between the mid-episode and last front frame
  max_run_after20      longest run of identical consecutive frames after frame 20
  stamp_last_change    index of the last frame whose front sensor stamp advanced
A healthy live stream has last_change close to T-1 (small frozen tail at the
very end is acceptable) and stamp_last_change advancing to the end.
"""
from __future__ import annotations

import ctypes
import glob
import os
import sys

import numpy as np

H5PY_PREFIX = os.path.expanduser("~/.local/opt/h5py/usr")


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
    import h5py  # noqa: WPS433
    return h5py


def check(path, h5py):
    with h5py.File(path, "r") as f:
        front = f["/observations/images/front"][:]
        stamps = f["/observations/front_stamps"][:] if "/observations/front_stamps" in f else None
    length = len(front)
    flat = front.reshape(length, -1)
    changed = np.zeros(length, dtype=bool)
    if length > 1:
        changed[1:] = np.any(flat[1:] != flat[:-1], axis=1)
    idx = np.nonzero(changed)[0]
    last_change = int(idx[-1]) if idx.size else -1
    # frozen tail = trailing frames identical to predecessor
    frozen_tail = length - 1 - last_change if length else 0
    mid_last_diff = float(np.mean(np.abs(
        front[length // 2].astype(np.int16) - front[-1].astype(np.int16))))
    # longest run of identical consecutive frames after the first 20 frames
    max_run = 0
    run = 0
    for i in range(21, length):
        if not changed[i]:
            run += 1
            max_run = max(max_run, run)
        else:
            run = 0
    stamp_last = -1
    if stamps is not None and length > 1:
        schanged = np.zeros(length, dtype=bool)
        schanged[1:] = stamps[1:] != stamps[:-1]
        sidx = np.nonzero(schanged)[0]
        stamp_last = int(sidx[-1]) if sidx.size else -1
    return {
        "T": length,
        "last_change": last_change,
        "frozen_tail": frozen_tail,
        "mid_last_diff": mid_last_diff,
        "max_run_after20": max_run,
        "stamp_last_change": stamp_last,
    }


def main():
    h5py = ensure_h5py()
    args = [a for a in sys.argv[1:]]
    episodes_dir = args[0] if args else "/home/wangjunjie/go2_d1_act_data/episodes"
    files = sorted(glob.glob(os.path.join(episodes_dir, "episode_*.hdf5")))
    if not files:
        print(f"no episodes found in {episodes_dir}")
        sys.exit(1)
    print(f"{'episode':<16} {'T':>4} {'last_chg':>8} {'frozen':>6} {'mid-last':>9} {'maxrun>20':>9} {'stamp_end':>9}  verdict")
    bad = 0
    for path in files:
        r = check(path, h5py)
        ok = (
            r["mid_last_diff"] > 0
            and r["frozen_tail"] <= 5
            and r["max_run_after20"] <= 5
        )
        if not ok:
            bad += 1
        name = os.path.basename(path)
        print(
            f"{name:<16} {r['T']:>4} {r['last_change']:>8} {r['frozen_tail']:>6} "
            f"{r['mid_last_diff']:>9.3f} {r['max_run_after20']:>9} {r['stamp_last_change']:>9}  "
            f"{'LIVE' if ok else 'FROZEN'}"
        )
    print(f"summary: {len(files) - bad}/{len(files)} live, {bad} frozen")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
