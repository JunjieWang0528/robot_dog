#!/usr/bin/env python3
"""Synchronized ACT episode recorder for the Go2 + D1 tabletop demo."""
from __future__ import annotations

import ctypes
import json
import os
import sys
import time
from typing import Dict, List, Optional

import numpy as np

ARM_STATE_JOINTS = [
    "d1_Joint1", "d1_Joint2", "d1_Joint3",
    "d1_Joint4", "d1_Joint5", "d1_Joint6",
    "d1_Joint_L", "d1_Joint_R",
]
SCENE_TOPIC = "/go2_d1/scene_camera/image_raw"
FRONT_TOPIC = "/go2_d1/front_camera/image_raw"
IMAGE_HEIGHT = 240
IMAGE_WIDTH = 320
FPS = 10.0
SAMPLE_PERIOD = 1.0 / FPS
H5PY_PREFIX = os.path.expanduser("~/.local/opt/h5py/usr")


def ensure_h5py():
    """Import h5py, including a user-local extract when the apt package is absent."""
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


def stamp_to_sec(stamp) -> float:
    if stamp is None:
        return float("nan")
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def pose_to_array(pose) -> np.ndarray:
    if pose is None:
        return np.full(7, np.nan, dtype=np.float32)
    return np.array(
        [
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ],
        dtype=np.float32,
    )


def qvel_from_qpos(qpos: np.ndarray, timestamps: np.ndarray) -> np.ndarray:
    """Finite-difference joint velocity. First sample is zero."""
    qpos = np.asarray(qpos, dtype=np.float32)
    timestamps = np.asarray(timestamps, dtype=np.float64)
    qvel = np.zeros_like(qpos, dtype=np.float32)
    if qpos.shape[0] < 2:
        return qvel
    dt = np.diff(timestamps)
    dt = np.where(dt > 1e-6, dt, 1e-6)
    qvel[1:] = ((qpos[1:] - qpos[:-1]) / dt[:, None]).astype(np.float32)
    return qvel


class ActEpisodeRecorder:
    def __init__(self, enabled: bool, output_path: str, log_fn):
        self.enabled = bool(enabled)
        self.output_path = output_path
        self.log = log_fn
        self.active = False
        self.meta: Dict = {}
        self.last_sample_wall = 0.0
        self.last_scene_stamp = None
        self.timestamps: List[float] = []
        self.scene_stamps: List[float] = []
        self.front_stamps: List[float] = []
        self.qpos: List[np.ndarray] = []
        self.actions: List[np.ndarray] = []
        self.scene_images: List[np.ndarray] = []
        self.front_images: List[np.ndarray] = []
        self.cube_poses: List[np.ndarray] = []

    def start(self, meta: Optional[Dict] = None):
        if not self.enabled:
            return
        self.active = True
        self.meta = dict(meta or {})
        self.last_sample_wall = 0.0
        self.last_scene_stamp = None
        self.timestamps.clear()
        self.scene_stamps.clear()
        self.front_stamps.clear()
        self.qpos.clear()
        self.actions.clear()
        self.scene_images.clear()
        self.front_images.clear()
        self.cube_poses.clear()
        self.log(f"ACT recorder started, writing later to {self.output_path}")

    def stop(self):
        self.active = False

    def discard(self):
        self.stop()
        self.qpos.clear()
        self.actions.clear()
        self.scene_images.clear()
        self.front_images.clear()
        self.timestamps.clear()
        if self.output_path and os.path.exists(self.output_path):
            os.remove(self.output_path)
        sidecar = os.path.splitext(self.output_path)[0] + ".json"
        if self.output_path and os.path.exists(sidecar):
            os.remove(sidecar)

    def maybe_sample(self, node) -> bool:
        if not self.enabled or not self.active:
            return False
        now = time.time()
        if self.last_sample_wall and (now - self.last_sample_wall) < (SAMPLE_PERIOD * 0.85):
            return False
        scene = getattr(node, "scene_image_rgb", None)
        front = getattr(node, "front_image_rgb", None)
        if scene is None or front is None:
            return False
        if scene.shape != (IMAGE_HEIGHT, IMAGE_WIDTH, 3) or front.shape != (IMAGE_HEIGHT, IMAGE_WIDTH, 3):
            return False
        scene_stamp = getattr(node, "scene_stamp", None)
        if scene_stamp is not None and scene_stamp == self.last_scene_stamp and self.timestamps:
            return False
        qpos = []
        action = []
        for name in ARM_STATE_JOINTS:
            if name not in node.joint_pos:
                return False
            qpos.append(float(node.joint_pos[name]))
            action.append(float(node.cmd_q.get(name, 0.0)))
        cube_pose = pose_to_array(node.cached_pose("red_cube"))
        self.timestamps.append(now)
        self.scene_stamps.append(stamp_to_sec(scene_stamp))
        self.front_stamps.append(stamp_to_sec(getattr(node, "front_stamp", None)))
        self.qpos.append(np.asarray(qpos, dtype=np.float32))
        self.actions.append(np.asarray(action, dtype=np.float32))
        self.scene_images.append(np.ascontiguousarray(scene, dtype=np.uint8))
        self.front_images.append(np.ascontiguousarray(front, dtype=np.uint8))
        self.cube_poses.append(cube_pose)
        self.last_sample_wall = now
        self.last_scene_stamp = scene_stamp
        return True

    def save(self, success: bool, extra_meta: Optional[Dict] = None) -> bool:
        self.stop()
        if not self.enabled:
            return True
        if not success:
            self.discard()
            return False
        length = len(self.timestamps)
        if length < 20:
            self.log(f"FAIL: ACT episode too short to save, T={length}")
            self.discard()
            return False
        qpos = np.stack(self.qpos, axis=0).astype(np.float32)
        action = np.stack(self.actions, axis=0).astype(np.float32)
        scene = np.stack(self.scene_images, axis=0).astype(np.uint8)
        front = np.stack(self.front_images, axis=0).astype(np.uint8)
        cube = np.stack(self.cube_poses, axis=0).astype(np.float32)
        timestamps = np.asarray(self.timestamps, dtype=np.float64)
        qvel = qvel_from_qpos(qpos, timestamps)
        if qpos.shape != (length, 8) or action.shape != (length, 8):
            self.log(f"FAIL: ACT qpos/action shape mismatch {qpos.shape} {action.shape}")
            self.discard()
            return False
        if scene.shape != (length, IMAGE_HEIGHT, IMAGE_WIDTH, 3):
            self.log(f"FAIL: scene image shape {scene.shape}")
            self.discard()
            return False
        scene_delta = float(np.mean(np.abs(scene[len(scene) // 2].astype(np.int16) - scene[0].astype(np.int16))))
        front_delta = float(np.mean(np.abs(front[len(front) // 2].astype(np.int16) - front[0].astype(np.int16))))
        front_blank = int(np.sum(front.reshape(length, -1).std(axis=1) < 18.0))
        if scene_delta < 0.4:
            self.log(f"FAIL: scene camera images barely change, mid-first mae={scene_delta:.3f}")
            self.discard()
            return False
        if front_delta < 0.4 or front_blank > max(8, length // 10):
            self.log(
                f"FAIL: front camera images are frozen or blank, "
                f"mid-first mae={front_delta:.3f} blank_frames={front_blank}/{length}"
            )
            self.discard()
            return False
        os.makedirs(os.path.dirname(self.output_path), exist_ok=True)
        meta = dict(self.meta)
        if extra_meta:
            meta.update(extra_meta)
        meta.update({
            "success": True,
            "fps": FPS,
            "num_steps": length,
            "joint_names": ARM_STATE_JOINTS,
            "image_topics": {
                "scene": SCENE_TOPIC,
                "front": FRONT_TOPIC,
            },
            "image_layout": "RGB uint8, height x width = 240 x 320",
            "qpos_units": "radians",
            "qvel_units": "arm rad/s, fingers m/s, finite difference of qpos",
            "action_units": "radians, commanded joint targets",
            "primary_act_camera": "scene",
        })
        h5py = ensure_h5py()
        tmp_path = self.output_path + ".tmp"
        with h5py.File(tmp_path, "w") as root:
            obs = root.create_group("observations")
            images = obs.create_group("images")
            obs.create_dataset("qpos", data=qpos, dtype="float32")
            obs.create_dataset("qvel", data=qvel, dtype="float32")
            images.create_dataset("scene", data=scene, dtype="uint8", compression="gzip", compression_opts=4)
            images.create_dataset("front", data=front, dtype="uint8", compression="gzip", compression_opts=4)
            root.create_dataset("action", data=action, dtype="float32")
            root.create_dataset("timestamps", data=timestamps, dtype="float64")
            obs.create_dataset("cube_pose", data=cube, dtype="float32")
            obs.create_dataset("scene_stamps", data=np.asarray(self.scene_stamps, dtype=np.float64))
            obs.create_dataset("front_stamps", data=np.asarray(self.front_stamps, dtype=np.float64))
            root.attrs["success"] = True
            root.attrs["fps"] = FPS
            root.attrs["seed"] = int(meta.get("seed", -1))
            root.attrs["joint_names"] = ",".join(ARM_STATE_JOINTS)
            root.attrs["scene_topic"] = SCENE_TOPIC
            root.attrs["front_topic"] = FRONT_TOPIC
            cube_start = meta.get("cube_start_pose")
            if cube_start is not None:
                root.attrs["cube_start_pose"] = np.asarray(cube_start, dtype=np.float32)
            root.attrs["sim"] = True
            root.attrs["scene_type"] = "tabletop"
        os.replace(tmp_path, self.output_path)
        sidecar = os.path.splitext(self.output_path)[0] + ".json"
        with open(sidecar, "w", encoding="utf-8") as handle:
            json.dump(meta, handle, indent=2, ensure_ascii=False)
        self.log(f"ACT episode saved: {self.output_path} T={length}")
        return True
