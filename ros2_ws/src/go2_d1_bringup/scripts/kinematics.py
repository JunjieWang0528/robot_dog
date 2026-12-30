#!/usr/bin/env python3
"""Minimal URDF forward kinematics and position IK for the D1 arm."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares


def _rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _origin_matrix(origin_el):
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if origin_el is not None:
        if origin_el.get("xyz"):
            xyz = [float(v) for v in origin_el.get("xyz").split()]
        if origin_el.get("rpy"):
            rpy = [float(v) for v in origin_el.get("rpy").split()]
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(rpy)
    t[:3, 3] = xyz
    return t


def _axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(4)
    axis = axis / n
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    c1 = 1.0 - c
    r = np.array([
        [c + x * x * c1, x * y * c1 - z * s, x * z * c1 + y * s],
        [y * x * c1 + z * s, c + y * y * c1, y * z * c1 - x * s],
        [z * x * c1 - y * s, z * y * c1 + x * s, c + z * z * c1],
    ])
    t = np.eye(4)
    t[:3, :3] = r
    return t


def _axis_translation(axis, dist):
    axis = np.asarray(axis, dtype=float)
    n = np.linalg.norm(axis)
    t = np.eye(4)
    if n >= 1e-12:
        t[:3, 3] = axis / n * dist
    return t


@dataclass
class Joint:
    name: str
    jtype: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float


class UrdfKinematics:
    def __init__(self, urdf_xml: str):
        root = ET.fromstring(urdf_xml)
        self.joints = {}
        self.child_to_joint = {}
        self.links = {el.get("name") for el in root.findall("link")}
        for el in root.findall("joint"):
            axis_el = el.find("axis")
            axis = [1.0, 0.0, 0.0]
            if axis_el is not None and axis_el.get("xyz"):
                axis = [float(v) for v in axis_el.get("xyz").split()]
            limit = el.find("limit")
            lower, upper = -math.pi, math.pi
            if limit is not None:
                lower = float(limit.get("lower", lower))
                upper = float(limit.get("upper", upper))
            joint = Joint(
                name=el.get("name"),
                jtype=el.get("type"),
                parent=el.find("parent").get("link"),
                child=el.find("child").get("link"),
                origin=_origin_matrix(el.find("origin")),
                axis=np.asarray(axis, dtype=float),
                lower=lower,
                upper=upper,
            )
            self.joints[joint.name] = joint
            self.child_to_joint[joint.child] = joint

    def chain(self, base_link: str, tip_link: str):
        names = []
        link = tip_link
        while link != base_link:
            joint = self.child_to_joint.get(link)
            if joint is None:
                raise RuntimeError(f"No joint connecting {link} toward {base_link}")
            names.append(joint.name)
            link = joint.parent
        names.reverse()
        return names

    def fk(self, base_link: str, tip_link: str, q: dict) -> np.ndarray:
        t = np.eye(4)
        for name in self.chain(base_link, tip_link):
            joint = self.joints[name]
            t = t @ joint.origin
            value = float(q.get(name, 0.0))
            if joint.jtype in ("revolute", "continuous"):
                t = t @ _axis_angle(joint.axis, value)
            elif joint.jtype == "prismatic":
                t = t @ _axis_translation(joint.axis, value)
        return t

    def solve_position_ik(
        self,
        base_link: str,
        tip_link: str,
        target_xyz,
        seed: dict,
        joint_names,
        extra_q=None,
        max_nfev=80,
    ):
        extra_q = extra_q or {}
        lower = np.array([self.joints[n].lower for n in joint_names], dtype=float)
        upper = np.array([self.joints[n].upper for n in joint_names], dtype=float)
        x0 = np.array([float(seed.get(n, 0.0)) for n in joint_names], dtype=float)
        x0 = np.clip(x0, lower, upper)
        target = np.asarray(target_xyz, dtype=float)

        def pack(x):
            q = dict(extra_q)
            q.update(seed)
            for name, value in zip(joint_names, x):
                q[name] = float(value)
            return q

        def residual(x):
            pose = self.fk(base_link, tip_link, pack(x))
            return pose[:3, 3] - target

        result = least_squares(
            residual,
            x0,
            bounds=(lower, upper),
            max_nfev=max_nfev,
            xtol=1e-8,
            ftol=1e-8,
        )
        q = pack(result.x)
        err = float(np.linalg.norm(residual(result.x)))
        return q, err, bool(result.success or err < 0.02)

    def solve_pose_ik(
        self,
        base_link: str,
        tip_link: str,
        target_xyz,
        target_rot,
        seed: dict,
        joint_names,
        extra_q=None,
        max_nfev=120,
    ):
        """Position IK that also keeps the tip orientation near target_rot."""
        extra_q = extra_q or {}
        lower = np.array([self.joints[n].lower for n in joint_names], dtype=float)
        upper = np.array([self.joints[n].upper for n in joint_names], dtype=float)
        x0 = np.array([float(seed.get(n, 0.0)) for n in joint_names], dtype=float)
        x0 = np.clip(x0, lower, upper)
        target = np.asarray(target_xyz, dtype=float)
        target_rot = np.asarray(target_rot, dtype=float)

        def pack(x):
            q = dict(extra_q)
            q.update(seed)
            for name, value in zip(joint_names, x):
                q[name] = float(value)
            return q

        def residual(x):
            pose = self.fk(base_link, tip_link, pack(x))
            pos = pose[:3, 3] - target
            rot = target_rot.T @ pose[:3, :3]
            rot_err = 0.5 * np.array([
                rot[2, 1] - rot[1, 2],
                rot[0, 2] - rot[2, 0],
                rot[1, 0] - rot[0, 1],
            ])
            return np.concatenate([1.6 * pos, 0.22 * rot_err])

        result = least_squares(
            residual,
            x0,
            bounds=(lower, upper),
            max_nfev=max_nfev,
            xtol=1e-8,
            ftol=1e-8,
        )
        q = pack(result.x)
        pose = self.fk(base_link, tip_link, q)
        err = float(np.linalg.norm(pose[:3, 3] - target))
        return q, err, bool(err < 0.02)
