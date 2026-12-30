#!/usr/bin/env python3
"""Automatic Go2 + D1 pick-and-place sequence for Gazebo Classic.

The dog approach is still a simulated base slide. The cube is grasped by
finger contact, carried by the arm, and released onto the place pad.
Images used by the sequence come from the fixed scene camera.
"""
from __future__ import annotations

import math
import os
import random
import sys
import time
from typing import Dict, Optional

import numpy as np

# ROS paths when launched from the start script without a full overlay in this process.
def _ensure_ros_paths():
    pyver = f"python{sys.version_info.major}.{sys.version_info.minor}"
    extras = [
        f"/opt/ros/humble/lib/{pyver}/site-packages",
        "/opt/ros/humble/local/lib/python3.10/dist-packages",
    ]
    ws = os.environ.get("D1_WS", "/home/wangjunjie/d1_ws")
    extras.append(os.path.join(ws, "install", "go2_d1_bringup", "lib", pyver, "site-packages"))
    for path in extras:
        if os.path.isdir(path) and path not in sys.path:
            sys.path.append(path)


_ensure_ros_paths()

import rclpy
from cv_bridge import CvBridge
from gazebo_msgs.msg import EntityState, LinkStates, ModelStates
from gazebo_msgs.srv import GetEntityState, SetEntityState
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from ament_index_python.packages import get_package_share_directory

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from kinematics import UrdfKinematics  # noqa: E402
from act_recorder import ActEpisodeRecorder  # noqa: E402


LEG_JOINTS = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
HEAD_JOINTS = ["Head_lower_joint", "front_camera_joint"]
HEAD_YAW_LIMIT = (-1.5, 1.5)
HEAD_PITCH_LIMIT = (-0.84, 0.44)
# Nominal pitch baked into the pitch joint origin rpy (0.90 rad down).
HEAD_BASE_PITCH = 0.90
ARM_JOINTS = [
    "d1_Joint1", "d1_Joint2", "d1_Joint3",
    "d1_Joint4", "d1_Joint5", "d1_Joint6",
]
FINGER_JOINTS = ["d1_Joint_L", "d1_Joint_R"]
FOOT_LINKS = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]

STAND = {
    "FL_hip_joint": 0.0, "FL_thigh_joint": 0.80, "FL_calf_joint": -1.60,
    "FR_hip_joint": 0.0, "FR_thigh_joint": 0.80, "FR_calf_joint": -1.60,
    "RL_hip_joint": 0.0, "RL_thigh_joint": 0.80, "RL_calf_joint": -1.60,
    "RR_hip_joint": 0.0, "RR_thigh_joint": 0.80, "RR_calf_joint": -1.60,
}

START_XY = (-0.55, 0.0)
STOP_XY = (0.20, 0.0)
CUBE_NAME = "red_cube"
ROBOT_NAME = "go2_d1"
PLACE_XYZ = np.array([0.50, 0.30, 0.210])
# Joint 0 leaves the fingers open. About 0.010 m pinches the 4 cm cube.
FINGER_OPEN = 0.0
FINGER_CLOSE = 0.011
CUBE_Z = 0.201
# Keep the random cube on the pick table and inside the top-down workspace.
CUBE_X_RANGE = (0.575, 0.640)
CUBE_Y_RANGE = (-0.05, 0.05)
# Grasp frame sits slightly above the cube center so the palm clears the top.
GRASP_Z_OFFSET = 0.008
IMAGE_DIR = os.environ.get("GO2_D1_IMAGE_DIR", "/tmp/go2_d1_fixed_camera")
LOG_PATH = os.environ.get("GO2_D1_LOG", "/tmp/go2_d1_demo.log")
# Top-down: gripper +X points down, finger opening stays along world Y.
TOP_DOWN_ROT = np.array([
    [0.0, 0.0, 1.0],
    [0.0, 1.0, 0.0],
    [-1.0, 0.0, 0.0],
])
TOP_DOWN_SEEDS = [
    {"d1_Joint1": 0.10, "d1_Joint2": 1.20, "d1_Joint3": -0.40, "d1_Joint4": 0.0, "d1_Joint5": 0.50, "d1_Joint6": -0.10},
    {"d1_Joint1": 0.00, "d1_Joint2": 0.90, "d1_Joint3": -0.80, "d1_Joint4": 0.0, "d1_Joint5": 0.80, "d1_Joint6": 0.00},
    {"d1_Joint1": 0.20, "d1_Joint2": 1.40, "d1_Joint3": -0.20, "d1_Joint4": 0.0, "d1_Joint5": 0.30, "d1_Joint6": -0.20},
    {"d1_Joint1": -0.15, "d1_Joint2": 1.10, "d1_Joint3": -0.60, "d1_Joint4": 0.0, "d1_Joint5": 0.40, "d1_Joint6": 0.15},
    {"d1_Joint1": 0.40, "d1_Joint2": 1.00, "d1_Joint3": -0.50, "d1_Joint4": 0.0, "d1_Joint5": 0.60, "d1_Joint6": -0.40},
]


class DemoNode(Node):
    def __init__(self):
        super().__init__("go2_d1_demo_sequence")
        self.bridge = CvBridge()
        self.joint_pos: Dict[str, float] = {}
        self.have_joints = False
        self.last_image = None
        self.have_image = False
        self.scene_image = None
        self.have_scene_image = False
        self.scene_image_rgb = None
        self.scene_stamp = None
        self.front_image = None
        self.front_image_rgb = None
        self.front_stamp = None
        self.have_front_image = False
        self.odom_pose = None
        self.model_poses = {}
        self.link_poses = {}
        self.kin: Optional[UrdfKinematics] = None
        self.image_index = 0
        self.stand_q = dict(STAND)
        self.arm_q = {n: 0.0 for n in ARM_JOINTS + FINGER_JOINTS}
        self.cmd_q = {**STAND, **self.arm_q}
        self.hold_xyz = np.array([START_XY[0], START_XY[1], 0.31])
        self.hold_yaw = 0.0
        self.holding = False
        self._hold_busy = False
        self.cube_locked_random = False

        urdf_path = os.path.join(
            get_package_share_directory("go2_d1_bringup"), "urdf", "go2_d1.urdf"
        )
        with open(urdf_path, "r", encoding="utf-8") as f:
            self.kin = UrdfKinematics(f.read())

        self.traj_pub = self.create_publisher(JointTrajectory, "/go2_d1/set_joint_trajectory", 10)
        for n in HEAD_JOINTS:
            self.cmd_q[n] = 0.0
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(Image, "/go2_d1/scene_camera/image_raw", self._on_scene_image, 5)
        self.create_subscription(Image, "/go2_d1/front_camera/image_raw", self._on_front_image, 5)
        self.create_subscription(Odometry, "/go2_d1/odom", self._on_odom, 10)
        self.create_subscription(ModelStates, "/gazebo/model_states", self._on_models, 10)
        self.create_subscription(LinkStates, "/gazebo/link_states", self._on_links, 10)

        self.get_cli = self.create_client(GetEntityState, "/gazebo/get_entity_state")
        self.set_cli = self.create_client(SetEntityState, "/gazebo/set_entity_state")
        self.hold_timer = self.create_timer(0.05, self._hold_and_follow)

        self.log_file = open(LOG_PATH, "w", encoding="utf-8")
        record_flag = os.environ.get("GO2_D1_RECORD", "").strip().lower()
        self.record_enabled = record_flag in ("1", "true", "yes", "on")
        skip_flag = os.environ.get("GO2_D1_SKIP_APPROACH", "").strip().lower()
        # Collection starts at the stop pose. The recorded episode is the
        # manipulation itself, and the head camera is pitched down at the table.
        self.skip_approach = self.record_enabled or skip_flag in ("1", "true", "yes", "on")
        episode_path = os.environ.get(
            "GO2_D1_EPISODE_PATH",
            "/home/wangjunjie/go2_d1_act_data/episodes/episode_000.hdf5",
        )
        self.recorder = ActEpisodeRecorder(self.record_enabled, episode_path, self.log)
        self.cube_seed = None
        self.cube_start_pose = None

    def log(self, msg: str):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        self.log_file.write(line + "\n")
        self.log_file.flush()
        self.get_logger().info(msg)

    def _on_joints(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self.joint_pos[name] = float(pos)
        self.have_joints = True

    def _convert_image(self, msg: Image):
        encoding = (msg.encoding or "").lower()
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        if encoding in ("rgb8", "rgb"):
            img = img[:, :, ::-1].copy()
        elif encoding in ("rgba8", "rgba"):
            img = img[:, :, :3][:, :, ::-1].copy()
        elif encoding not in ("bgr8", "bgr"):
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        return img

    def _convert_image_rgb(self, msg: Image):
        encoding = (msg.encoding or "").lower()
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        if encoding in ("bgr8", "bgr"):
            rgb = img[:, :, ::-1]
        elif encoding in ("bgra8", "bgra"):
            rgb = img[:, :, :3][:, :, ::-1]
        elif encoding in ("rgba8", "rgba"):
            rgb = img[:, :, :3]
        elif encoding in ("rgb8", "rgb"):
            rgb = img[:, :, :3]
        else:
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        return np.ascontiguousarray(rgb, dtype=np.uint8)

    def _on_scene_image(self, msg: Image):
        try:
            self.scene_image = self._convert_image(msg)
            self.scene_image_rgb = self._convert_image_rgb(msg)
            self.scene_stamp = msg.header.stamp
            self.have_scene_image = True
            if self.recorder.active:
                self.recorder.maybe_sample(self)
        except Exception as exc:
            self.get_logger().warn(f"scene camera convert failed: {exc}")

    def _on_front_image(self, msg: Image):
        try:
            self.front_image = self._convert_image(msg)
            self.front_image_rgb = self._convert_image_rgb(msg)
            self.front_stamp = msg.header.stamp
            self.have_front_image = True
        except Exception as exc:
            self.get_logger().warn(f"front camera convert failed: {exc}")

    def aim_head_at_cube(self):
        """Point the pan/tilt head camera at the red cube every control tick.

        With the old fixed 0.90 rad tilt, the arm and cube leave the 80 deg FOV
        from the carry phase onward, so the front stream records one static
        table render for the rest of the episode. Aiming keeps the manipulation
        framed, and the joint targets below are also recorded as ACT head
        actions.
        """
        cube = self.cube_xyz()
        base = self.robot_xyz()
        if cube is None or base is None:
            return
        # Cube relative to the front camera link (base frame).
        v = cube - base - np.array([0.32715, -0.00003, 0.04297])
        horizon = math.hypot(v[0], v[1])
        if horizon < 1e-4:
            return
        az = math.atan2(v[1], v[0])
        el = math.atan2(v[2], horizon)
        # Pitch joint value adds to the nominal 0.90 rad origin tilt, and a
        # positive tilt points the gaze below the horizon:
        # gaze elevation = -(HEAD_BASE_PITCH + joint)  =>  joint = -el - 0.90
        pitch = float(np.clip(-el - HEAD_BASE_PITCH, *HEAD_PITCH_LIMIT))
        yaw = float(np.clip(az, *HEAD_YAW_LIMIT))
        self.cmd_q["Head_lower_joint"] = yaw
        self.cmd_q["front_camera_joint"] = pitch

    def _on_odom(self, msg: Odometry):
        self.odom_pose = msg.pose.pose

    def _on_models(self, msg: ModelStates):
        self.model_poses = {name: pose for name, pose in zip(msg.name, msg.pose)}

    def _on_links(self, msg: LinkStates):
        self.link_poses = {name: pose for name, pose in zip(msg.name, msg.pose)}

    def cached_pose(self, name: str) -> Optional[Pose]:
        if name in self.model_poses:
            return self.model_poses[name]
        if name in self.link_poses:
            return self.link_poses[name]
        alt = f"{ROBOT_NAME}::{name}"
        if alt in self.link_poses:
            return self.link_poses[alt]
        return None

    def spin_wait(self, pred, timeout, label):
        deadline = time.time() + timeout
        while time.time() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.recorder.active:
                self.recorder.maybe_sample(self)
            if pred():
                return True
        self.log(f"TIMEOUT waiting for {label}")
        return False

    def wait_services(self, timeout=30.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.get_cli.wait_for_service(timeout_sec=0.5) and self.set_cli.wait_for_service(timeout_sec=0.5):
                return True
        # Fallback names without /gazebo prefix
        self.get_cli = self.create_client(GetEntityState, "/get_entity_state")
        self.set_cli = self.create_client(SetEntityState, "/set_entity_state")
        deadline = time.time() + 10.0
        while time.time() < deadline:
            if self.get_cli.wait_for_service(timeout_sec=0.5) and self.set_cli.wait_for_service(timeout_sec=0.5):
                return True
        return False

    def get_entity(self, name: str, ref="world") -> Optional[Pose]:
        cached = self.cached_pose(name)
        if cached is not None:
            return cached
        req = GetEntityState.Request()
        req.name = name
        req.reference_frame = ref
        fut = self.get_cli.call_async(req)
        end = time.time() + 1.5
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            cached = self.cached_pose(name)
            if cached is not None:
                return cached
            if fut.done():
                res = fut.result()
                if res is not None and res.success:
                    return res.state.pose
                return None
        return self.cached_pose(name)

    def set_entity_pose_async(self, name: str, xyz, yaw=0.0):
        if name == CUBE_NAME and self.cube_locked_random:
            self.log("WARN: refused to move the cube with set_entity_state after randomization")
            return
        st = EntityState()
        st.name = name
        st.pose.position.x = float(xyz[0])
        st.pose.position.y = float(xyz[1])
        st.pose.position.z = float(xyz[2])
        st.pose.orientation.z = math.sin(yaw * 0.5)
        st.pose.orientation.w = math.cos(yaw * 0.5)
        st.twist = Twist()
        st.reference_frame = "world"
        req = SetEntityState.Request()
        req.state = st
        self.set_cli.call_async(req)

    def set_entity_pose(self, name: str, xyz, yaw=0.0):
        if name == CUBE_NAME and self.cube_locked_random:
            self.log("WARN: refused to move the cube with set_entity_state after randomization")
            return False
        st = EntityState()
        st.name = name
        st.pose.position.x = float(xyz[0])
        st.pose.position.y = float(xyz[1])
        st.pose.position.z = float(xyz[2])
        st.pose.orientation.z = math.sin(yaw * 0.5)
        st.pose.orientation.w = math.cos(yaw * 0.5)
        st.twist = Twist()
        st.reference_frame = "world"
        req = SetEntityState.Request()
        req.state = st
        fut = self.set_cli.call_async(req)
        end = time.time() + 2.0
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if fut.done():
                return True
        return False

    def publish_hold_joints(self, duration=0.12):
        # Continuously re-aim the pan/tilt head at the cube so the front
        # camera keeps the manipulation framed (see aim_head_at_cube).
        if self.holding:
            self.aim_head_at_cube()
        names = LEG_JOINTS + ARM_JOINTS + FINGER_JOINTS + HEAD_JOINTS
        traj = JointTrajectory()
        traj.header.frame_id = "base"
        traj.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = [float(self.cmd_q.get(n, 0.0)) for n in names]
        sec = int(duration)
        nsec = int((duration - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        traj.points = [pt]
        self.traj_pub.publish(traj)

    def send_joints(self, q: dict, duration=1.0):
        names = LEG_JOINTS + ARM_JOINTS + FINGER_JOINTS
        start = {n: float(self.cmd_q.get(n, 0.0)) for n in names}
        goal = {n: float(q.get(n, start[n])) for n in names}
        steps = max(8, int(duration / 0.08))
        dt = duration / steps
        # Interpolate so the plugin does not jump straight to the final pose.
        for i in range(1, steps + 1):
            a = i / steps
            for n in names:
                self.cmd_q[n] = start[n] + (goal[n] - start[n]) * a
            step_end = time.time() + dt
            while time.time() < step_end and rclpy.ok():
                self.publish_hold_joints(duration=0.12)
                self.hold_robot_if_needed()
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.recorder.active:
                    self.recorder.maybe_sample(self)
        for n in names:
            self.cmd_q[n] = goal[n]
        settle_end = time.time() + 0.6
        while time.time() < settle_end and rclpy.ok():
            self.publish_hold_joints(duration=0.12)
            self.hold_robot_if_needed()
            rclpy.spin_once(self, timeout_sec=0.04)
            if self.recorder.active:
                self.recorder.maybe_sample(self)

    def current_q(self):
        q = dict(self.stand_q)
        q.update(self.arm_q)
        q.update({k: self.joint_pos.get(k, q.get(k, 0.0)) for k in self.joint_pos})
        return q

    def stand_height(self) -> float:
        q = dict(STAND)
        zs = []
        for foot in FOOT_LINKS:
            pose = self.kin.fk("base", foot, q)
            zs.append(pose[2, 3])
        # Spawn so feet sit just above the ground.
        return float(-min(zs) + 0.012)

    def robot_xyz(self):
        pose = self.cached_pose(ROBOT_NAME) or self.cached_pose("base")
        if pose is not None:
            return np.array([pose.position.x, pose.position.y, pose.position.z])
        if self.odom_pose is not None:
            p = self.odom_pose.position
            return np.array([p.x, p.y, p.z])
        pose = self.get_entity(ROBOT_NAME)
        if pose is None:
            return None
        return np.array([pose.position.x, pose.position.y, pose.position.z])

    def cube_xyz(self):
        pose = self.cached_pose(CUBE_NAME) or self.get_entity(CUBE_NAME)
        if pose is None:
            return None
        return np.array([pose.position.x, pose.position.y, pose.position.z])

    def link_xyz(self, name: str):
        pose = self.cached_pose(name)
        if pose is None:
            return None
        return np.array([pose.position.x, pose.position.y, pose.position.z])

    def grasp_xyz_world(self):
        pose = self.cached_pose("d1_grasp_frame")
        if pose is not None:
            return np.array([pose.position.x, pose.position.y, pose.position.z])
        robot = self.robot_xyz()
        if robot is None:
            return None
        q = self.current_q()
        tip = self.kin.fk("base", "d1_grasp_frame", q)
        return robot + tip[:3, 3]

    def detect_red_cube(self, img=None, source="scene_camera"):
        if img is None:
            img = self.scene_image
        if img is None:
            return False, None, "no_image"
        b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
        mask = (r > 120) & (r > g + 40) & (r > b + 40)
        area = int(mask.sum())
        try:
            import cv2
            cv2.imwrite("/tmp/go2_d1_detect.png", img)
            cv2.imwrite(f"/tmp/go2_d1_detect_{source}.png", img)
        except Exception:
            pass
        if float(img.std()) < 5.0:
            return False, None, f"blank_or_flat_image std={float(img.std()):.2f}"
        if area < 40:
            return False, None, f"red_area={area} encoding_checked mean={float(img.mean()):.1f}"
        ys, xs = np.nonzero(mask)
        cx, cy = float(xs.mean()), float(ys.mean())
        return True, (cx, cy, area), f"{source} red_area={area} centroid=({cx:.1f},{cy:.1f})"

    def hold_robot_if_needed(self):
        if not self.holding:
            return
        if self.skip_approach:
            return
        pose = self.robot_xyz()
        if pose is None:
            return
        if float(np.linalg.norm(pose - self.hold_xyz)) > 0.004:
            self.set_entity_pose_async(ROBOT_NAME, self.hold_xyz, yaw=self.hold_yaw)

    def front_camera_usable(self) -> bool:
        img = self.front_image_rgb
        if img is None:
            return False
        if float(img.std()) < 12.0:
            return False
        return int(img.max()) > 180

    def move_base(self, start, goal, z, steps=24, dt=0.12):
        self.log(
            "SIMULATED APPROACH: sliding Go2 base to the stop pose. "
            "This is not a real quadruped gait."
        )
        for i in range(1, steps + 1):
            a = i / steps
            x = start[0] + (goal[0] - start[0]) * a
            y = start[1] + (goal[1] - start[1]) * a
            self.hold_xyz = np.array([x, y, z])
            self.set_entity_pose(ROBOT_NAME, (x, y, z), yaw=0.0)
            t_end = time.time() + dt
            while time.time() < t_end and rclpy.ok():
                self.publish_hold_joints(duration=0.1)
                rclpy.spin_once(self, timeout_sec=0.02)
        # Hold still. A second pose write refreshes the onboard camera after
        # Gazebo Classic drops one rendered frame following set_entity_state.
        self.hold_xyz = np.array([goal[0], goal[1], z])
        self.set_entity_pose(ROBOT_NAME, (goal[0], goal[1], z), yaw=0.0)
        time.sleep(0.4)
        self.set_entity_pose(ROBOT_NAME, (goal[0], goal[1], z + 0.0005), yaw=0.0)
        time.sleep(0.3)
        self.set_entity_pose(ROBOT_NAME, (goal[0], goal[1], z), yaw=0.0)
        time.sleep(1.2)
        rclpy.spin_once(self, timeout_sec=0.1)

    def solve_arm_ik(self, target, keep_rot, seed):
        extra = dict(self.stand_q)
        extra.update({n: self.arm_q.get(n, 0.0) for n in FINGER_JOINTS})
        candidates = [dict(seed)]
        for extra_seed in TOP_DOWN_SEEDS:
            packed_seed = dict(seed)
            packed_seed.update(extra_seed)
            candidates.append(packed_seed)
        best = None
        target = np.asarray(target, dtype=float)
        for cand in candidates:
            packed = {**extra, **cand}
            if keep_rot is None:
                q, err, ok = self.kin.solve_position_ik(
                    "base",
                    "d1_grasp_frame",
                    target,
                    seed=packed,
                    joint_names=ARM_JOINTS,
                    extra_q=extra,
                )
                rot_err = 0.0
            else:
                q, err, ok = self.kin.solve_pose_ik(
                    "base",
                    "d1_grasp_frame",
                    target,
                    keep_rot,
                    seed=packed,
                    joint_names=ARM_JOINTS,
                    extra_q=extra,
                    max_nfev=160,
                )
                pose = self.kin.fk("base", "d1_grasp_frame", q)
                rot_err = float(np.linalg.norm(pose[:3, :3] - keep_rot))
            score = float(err) + 0.12 * rot_err
            if best is None or score < best[0]:
                best = (score, q, float(err), rot_err, bool(ok and err < 0.02))
            if err < 0.008 and rot_err < 0.08:
                break
        return best[1], best[2], best[3], best[4]

    def move_arm_xyz(self, target, duration=1.6, seed=None, keep_rot=None):
        seed = dict(seed or self.arm_q)
        q, err, rot_err, ok = self.solve_arm_ik(target, keep_rot, seed)
        self.log(
            f"IK target={np.round(target, 3).tolist()} err={err:.4f} "
            f"rot_err={rot_err:.3f} ok={ok}"
        )
        for n in ARM_JOINTS:
            self.arm_q[n] = q[n]
        cmd = dict(self.stand_q)
        cmd.update(self.arm_q)
        self.send_joints(cmd, duration=duration)
        self.wait_for_arm()
        self.log_grasp_state("after_move")
        return err

    def arm_joint_error(self):
        err = 0.0
        for name in ARM_JOINTS + FINGER_JOINTS:
            err = max(err, abs(self.joint_pos.get(name, 0.0) - self.cmd_q.get(name, 0.0)))
        return err

    def wait_for_arm(self, timeout=8.0, tol=0.06):
        deadline = time.time() + timeout
        while time.time() < deadline and rclpy.ok():
            self.publish_hold_joints(duration=0.1)
            self.hold_robot_if_needed()
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.recorder.active:
                self.recorder.maybe_sample(self)
            if self.arm_joint_error() <= tol:
                return True
        lagging = []
        for name in ARM_JOINTS + FINGER_JOINTS:
            err = abs(self.joint_pos.get(name, 0.0) - self.cmd_q.get(name, 0.0))
            if err > tol:
                lagging.append(
                    f"{name}: actual={self.joint_pos.get(name, float('nan')):.3f} "
                    f"cmd={self.cmd_q.get(name, float('nan')):.3f} err={err:.3f}"
                )
        self.log(f"WARN: arm joint error still {self.arm_joint_error():.3f}; " + "; ".join(lagging))
        return False

    def grasp_rotation(self):
        q = self.current_q()
        return self.kin.fk("base", "d1_grasp_frame", q)[:3, :3].copy()

    def set_gripper(self, opening, duration=0.8):
        self.arm_q["d1_Joint_L"] = opening
        self.arm_q["d1_Joint_R"] = opening
        cmd = dict(self.stand_q)
        cmd.update(self.arm_q)
        self.send_joints(cmd, duration=duration)

    def _hold_and_follow(self):
        # Timer callbacks must not spin or wait on services.
        if self.holding:
            self.publish_hold_joints(duration=0.08)

    def save_fixed_camera(self, tag: str):
        if self.scene_image is None:
            return
        os.makedirs(IMAGE_DIR, exist_ok=True)
        path = os.path.join(IMAGE_DIR, f"{self.image_index:03d}_{tag}.png")
        self.image_index += 1
        try:
            import cv2
            cv2.imwrite(path, self.scene_image)
            self.log(f"Fixed camera image saved: {path}")
        except Exception as exc:
            self.log(f"WARN: could not save fixed camera image: {exc}")

    def randomize_cube(self):
        seed_text = os.environ.get("CUBE_SEED", "")
        seed = int(seed_text) if seed_text else int(time.time())
        rng = random.Random(seed)
        x = rng.uniform(*CUBE_X_RANGE)
        y = rng.uniform(*CUBE_Y_RANGE)
        target = np.array([x, y, CUBE_Z])
        pose = None
        for _ in range(12):
            self.set_entity_pose(CUBE_NAME, (x, y, CUBE_Z), yaw=0.0)
            time.sleep(0.25)
            rclpy.spin_once(self, timeout_sec=0.1)
            pose = self.cube_xyz()
            if pose is not None and float(np.linalg.norm(pose - target)) < 0.015:
                break
        time.sleep(0.6)
        rclpy.spin_once(self, timeout_sec=0.1)
        pose = self.cube_xyz()
        self.cube_locked_random = True
        self.cube_seed = seed
        self.cube_start_pose = None if pose is None else np.array(pose, dtype=float)
        self.log(
            f"Random cube seed={seed} target={np.round(target, 3).tolist()} "
            f"actual={None if pose is None else np.round(pose, 3).tolist()}"
        )
        return pose

    def hold_for(self, seconds: float):
        end = time.time() + float(seconds)
        while time.time() < end and rclpy.ok():
            self.publish_hold_joints(duration=0.1)
            self.hold_robot_if_needed()
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.recorder.active:
                self.recorder.maybe_sample(self)

    def start_act_recording(self):
        if not self.record_enabled:
            return True
        if not self.spin_wait(lambda: self.have_front_image and self.front_camera_usable(), 12, "usable front camera"):
            self.log("FAIL: front camera image is missing or frozen for ACT recording")
            return False
        cube = self.cube_start_pose
        self.recorder.start({
            "seed": self.cube_seed,
            "cube_start_pose": None if cube is None else [float(v) for v in cube],
            "cube_x_range": list(CUBE_X_RANGE),
            "cube_y_range": list(CUBE_Y_RANGE),
            "cube_z": CUBE_Z,
            "place_xyz": [float(v) for v in PLACE_XYZ],
        })
        self.hold_for(0.8)
        self.log(f"ACT pre-grasp still recorded, samples={len(self.recorder.timestamps)}")
        return True

    def finish_act_recording(self, success: bool) -> bool:
        if not self.record_enabled:
            return True
        extra = {
            "cube_end_pose": None if self.cube_xyz() is None else [float(v) for v in self.cube_xyz()],
        }
        if success:
            return self.recorder.save(True, extra)
        self.recorder.discard()
        return False

    def cube_held(self, max_dist=0.06):
        grasp = self.grasp_xyz_world()
        cube = self.cube_xyz()
        if grasp is None or cube is None:
            return False, None
        dist = float(np.linalg.norm(grasp - cube))
        return dist <= max_dist, dist

    def log_grasp_state(self, tag: str):
        grasp = self.grasp_xyz_world()
        cube = self.cube_xyz()
        left = self.link_xyz("d1_Empty_Link_L")
        right = self.link_xyz("d1_Empty_Link_R")
        dist = None if grasp is None or cube is None else float(np.linalg.norm(grasp - cube))
        self.log(
            f"STATE {tag}: grasp={None if grasp is None else np.round(grasp, 3).tolist()} "
            f"cube={None if cube is None else np.round(cube, 3).tolist()} "
            f"L={None if left is None else np.round(left, 3).tolist()} "
            f"R={None if right is None else np.round(right, 3).tolist()} "
            f"dist={None if dist is None else round(dist, 4)} "
            f"fingers=({self.joint_pos.get('d1_Joint_L')}, {self.joint_pos.get('d1_Joint_R')}) "
            f"joint_err={self.arm_joint_error():.3f}"
        )
        rot = self.grasp_rotation()
        self.log(
            f"STATE {tag} grasp_axes x={np.round(rot[:, 0], 3).tolist()} "
            f"y={np.round(rot[:, 1], 3).tolist()} z={np.round(rot[:, 2], 3).tolist()}"
        )

    def cube_between_fingers(self, cube, left, right, max_along=0.03):
        if cube is None or left is None or right is None:
            return False
        mid = 0.5 * (left + right)
        # Finger link origins sit above the pads, so judge the straddle in XY.
        opening = (right - left)[:2]
        gap = float(np.linalg.norm(opening))
        if gap < 1e-4:
            return False
        axis = opening / gap
        along = float(np.dot((cube - left)[:2], axis))
        lateral = abs(float((cube - mid)[0] * (-axis[1]) + (cube - mid)[1] * axis[0]))
        return 0.0 < along < gap and lateral <= max_along

    def run(self) -> int:
        self.log("=== Go2 + D1 pick-place demo start ===")
        self.log("Waiting for Gazebo services, combined model, joints, camera...")
        if not self.wait_services():
            self.log("FAIL: Gazebo get/set_entity_state services unavailable")
            return 2

        if not self.spin_wait(lambda: self.cached_pose(ROBOT_NAME) is not None, 60, "go2_d1 spawn"):
            self.log("FAIL: combined model go2_d1 did not spawn")
            return 2
        self.log("VERIFY spawn: combined model go2_d1 is present")

        if not self.spin_wait(lambda: self.have_joints, 40, "/joint_states"):
            self.log("FAIL: no joint states")
            return 2
        missing = [j for j in LEG_JOINTS + ARM_JOINTS if j not in self.joint_pos]
        if missing:
            self.log(f"WARN: missing joints in /joint_states: {missing}")
        else:
            self.log("VERIFY joints: 12 leg joints and D1 arm joints are published")

        z = self.stand_height()
        self.log(f"Standing base height from URDF FK: {z:.3f} m")
        spawn_xy = STOP_XY if self.skip_approach else START_XY
        self.hold_xyz = np.array([spawn_xy[0], spawn_xy[1], z])
        self.holding = True
        self.send_joints({**STAND, **{n: 0.0 for n in ARM_JOINTS + FINGER_JOINTS}}, duration=1.2)
        if not self.skip_approach:
            self.set_entity_pose(ROBOT_NAME, (START_XY[0], START_XY[1], z), yaw=0.0)

        cube0 = self.randomize_cube()
        self.log(f"Cube start pose: {None if cube0 is None else np.round(cube0, 3).tolist()}")
        if cube0 is None:
            self.log("FAIL: cube pose unavailable after randomization")
            return 2

        # 1. Approach and stop
        if self.skip_approach:
            self.log(
                "ACT collection: dog spawned at the stop pose. "
                "The simulated base slide is skipped; the episode records the manipulation."
            )
        else:
            self.move_base(START_XY, STOP_XY, z)
        pose = self.robot_xyz()
        if pose is None:
            self.log("FAIL: cannot read robot pose after approach")
            return 3
        stop_err = math.hypot(pose[0] - STOP_XY[0], pose[1] - STOP_XY[1])
        self.log(f"Dog pose after approach: {np.round(pose, 3).tolist()} xy_err={stop_err:.3f}")
        if stop_err > 0.06:
            self.log("FAIL: dog did not reach the stop pose")
            return 3
        self.log("VERIFY stop: dog reached the stop pose and is holding still before arm motion")

        # 2. Fixed camera sees the object. Grasp planning still uses the
        # simulated cube pose; ACT training later will use these images.
        cam_ok = self.spin_wait(lambda: self.have_scene_image, 12, "fixed scene camera")
        detected = False
        detect_info = ""
        if cam_ok:
            t_end = time.time() + 8.0
            while time.time() < t_end:
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.scene_image is None:
                    continue
                detected, _, detect_info = self.detect_red_cube(self.scene_image, "scene_camera")
                if detected:
                    break
            self.log(f"Fixed camera detection: {detect_info}")
        if not detected:
            self.log("FAIL: fixed camera did not see the red cube")
            return 4
        self.save_fixed_camera("before_grasp")
        self.log("VERIFY detect: fixed camera saw the red cube")

        cube = self.cube_xyz()
        if cube is None:
            cube = np.array([0.62, 0.00, 0.201])
        robot = self.robot_xyz()
        place_rel = PLACE_XYZ - robot

        def rel_cube():
            current = self.cube_xyz()
            base = self.robot_xyz()
            if current is None or base is None:
                return cube - robot
            return current - base

        # Record the manipulation episode from just before the arm starts.
        if not self.start_act_recording():
            return 4

        # 3. Grasp with a top-down pose so the fingers straddle the cube.
        self.log("Arm: open gripper")
        self.set_gripper(FINGER_OPEN, duration=0.7)

        cube_rel = rel_cube()
        pre = cube_rel + np.array([0.0, 0.0, 0.10])
        grasp = cube_rel + np.array([0.0, 0.0, GRASP_Z_OFFSET])
        lift = cube_rel + np.array([0.0, 0.0, 0.13])
        self.log("Arm: move to pregrasp with top-down pose")
        self.move_arm_xyz(pre, duration=2.2, seed=TOP_DOWN_SEEDS[0], keep_rot=TOP_DOWN_ROT)
        cube_now = self.cube_xyz()
        if cube_now is not None and cube0 is not None:
            self.log(f"Cube after pregrasp: {np.round(cube_now, 3).tolist()}")
        cube_rel = rel_cube()
        grasp = cube_rel + np.array([0.0, 0.0, GRASP_Z_OFFSET])
        lift = cube_rel + np.array([0.0, 0.0, 0.13])
        self.log("Arm: descend onto the cube")
        mid = cube_rel + np.array([0.0, 0.0, 0.045])
        self.move_arm_xyz(mid, duration=1.5, keep_rot=TOP_DOWN_ROT)
        cube_before_close = self.cube_xyz()
        self.move_arm_xyz(grasp, duration=1.6, keep_rot=TOP_DOWN_ROT)
        cube_before_close = self.cube_xyz()
        self.log(
            "Finger joints before close: "
            f"L={self.joint_pos.get('d1_Joint_L')} R={self.joint_pos.get('d1_Joint_R')}"
        )
        self.log_grasp_state("before_close")
        grasp_now = self.grasp_xyz_world()
        if self.arm_joint_error() > 0.22:
            self.log("FAIL: arm joints did not follow the grasp command")
            return 5
        if grasp_now is None or cube_before_close is None or float(np.linalg.norm(grasp_now - cube_before_close)) > 0.045:
            self.log("FAIL: gripper did not reach the cube before closing")
            return 5
        if cube_before_close is not None and cube0 is not None:
            shift = float(np.linalg.norm(cube_before_close[:2] - cube0[:2]))
            self.log(f"Cube XY shift before close: {shift:.4f} m")
            if shift > 0.030:
                self.log("FAIL: cube was pushed away before the fingers closed")
                return 5
        self.log("Arm: close gripper on the cube")
        self.set_gripper(FINGER_CLOSE, duration=1.6)
        self.hold_for(0.5)
        held, dist = self.cube_held()
        self.log(
            "Finger joints after close: "
            f"L={self.joint_pos.get('d1_Joint_L')} R={self.joint_pos.get('d1_Joint_R')}"
        )
        self.log_grasp_state("after_close")
        left = self.link_xyz("d1_Empty_Link_L")
        right = self.link_xyz("d1_Empty_Link_R")
        cube_closed = self.cube_xyz()
        between = self.cube_between_fingers(cube_closed, left, right)
        self.log(f"Contact check after close: held={held} dist={dist} between={between}")
        left_closed = float(self.joint_pos.get("d1_Joint_L", 0.0))
        right_closed = float(self.joint_pos.get("d1_Joint_R", 0.0))
        pinched = left_closed > 0.004 and right_closed > 0.004
        self.log(
            f"Finger pinch check: pinched={pinched} L={left_closed:.4f} R={right_closed:.4f}"
        )
        if not held or not between or not pinched:
            self.log("FAIL: fingers closed but the cube is not between them")
            return 5
        cube_before_lift = self.cube_xyz()
        self.save_fixed_camera("closed")
        self.log("Arm: lift")
        mid_lift = cube_rel + np.array([0.0, 0.0, 0.07])
        self.move_arm_xyz(mid_lift, duration=1.6, keep_rot=TOP_DOWN_ROT)
        self.move_arm_xyz(lift, duration=1.8, keep_rot=TOP_DOWN_ROT)
        self.hold_for(0.5)
        cube_after_lift = self.cube_xyz()
        held, dist = self.cube_held()
        self.log_grasp_state("after_lift")
        self.log(
            f"Cube after lift: before={None if cube_before_lift is None else np.round(cube_before_lift, 3).tolist()} "
            f"after={None if cube_after_lift is None else np.round(cube_after_lift, 3).tolist()} "
            f"held={held} dist={dist}"
        )
        moved = (
            cube0 is not None and cube_after_lift is not None
            and float(np.linalg.norm(cube_after_lift - cube0)) > 0.04
            and cube_after_lift[2] > cube0[2] + 0.04
            and held
        )
        if not moved:
            self.log("FAIL: contact grasp did not carry the cube with the arm")
            return 5
        self.save_fixed_camera("lifted")
        self.log("VERIFY grasp: cube stayed in the closed fingers and rose with the arm")

        # 4. Place by carrying the cube over the pad and opening the fingers.
        self.log("Arm: carry to place target")
        hover = place_rel + np.array([0.0, 0.0, 0.12])
        place = place_rel + np.array([0.0, 0.0, 0.018])
        self.move_arm_xyz(hover, duration=2.4, keep_rot=TOP_DOWN_ROT)
        held, dist = self.cube_held()
        cube_carry = self.cube_xyz()
        self.log(
            f"Cube while carrying: {None if cube_carry is None else np.round(cube_carry, 3).tolist()} "
            f"held={held} dist={dist}"
        )
        if not held or cube_carry is None or cube_carry[2] < cube0[2] + 0.03:
            self.log(f"FAIL: cube slipped while carrying, dist={dist}")
            return 6
        self.move_arm_xyz(place, duration=2.0, keep_rot=TOP_DOWN_ROT)
        self.save_fixed_camera("before_release")
        cube_before_release = self.cube_xyz()
        self.log(
            f"Cube before release: {None if cube_before_release is None else np.round(cube_before_release, 3).tolist()}"
        )
        self.log("Arm: open gripper and release onto the pad")
        self.set_gripper(FINGER_OPEN, duration=1.0)
        retreat = place_rel + np.array([0.0, 0.0, 0.12])
        self.move_arm_xyz(retreat, duration=1.4, keep_rot=TOP_DOWN_ROT)
        self.hold_for(0.8)
        cube_end = self.cube_xyz()
        self.log(f"Cube end pose: {None if cube_end is None else np.round(cube_end, 3).tolist()}")
        if cube_end is None or float(np.linalg.norm(cube_end[:2] - PLACE_XYZ[:2])) > 0.08:
            self.log("FAIL: object did not end near the place target")
            return 6
        if cube_end[2] < 0.16 or cube_end[2] > 0.26:
            self.log("FAIL: object is not resting on the place pad")
            return 6
        if cube_before_release is not None and cube_end is not None:
            if float(np.linalg.norm(cube_end - cube_before_release)) < 0.005 and cube_end[2] > 0.24:
                self.log("FAIL: cube did not settle after release")
                return 6
        self.save_fixed_camera("placed")
        self.log("VERIFY place: arm released the cube onto the place target")

        # 5. Arm zero
        self.log("Arm: return to zero")
        self.arm_q = {n: 0.0 for n in ARM_JOINTS + FINGER_JOINTS}
        self.send_joints({**STAND, **self.arm_q}, duration=2.0)
        self.hold_for(0.5)
        rclpy.spin_once(self, timeout_sec=0.2)
        zero_err = 0.0
        for n in ARM_JOINTS:
            zero_err = max(zero_err, abs(self.joint_pos.get(n, 99.0)))
        self.log(f"Arm max |joint| after zero: {zero_err:.3f} rad")
        if zero_err > 0.15:
            self.log("FAIL: arm did not return near zero")
            return 7
        self.log("VERIFY zero: arm returned near zero")
        if not self.finish_act_recording(True):
            self.log("FAIL: could not save ACT episode")
            return 8
        self.log("=== DEMO SUCCESS ===")
        exit_on_done = os.environ.get("GO2_D1_EXIT_ON_DONE", "").strip().lower()
        if self.record_enabled or exit_on_done in ("1", "true", "yes", "on"):
            self.log("Collection/headless run complete. Exiting sequence.")
            return 0
        # Keep holding the final pose so the scene stays inspectable.
        self.log("Holding final pose. Stop the launch with Ctrl+C.")
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        return 0


def main():
    rclpy.init()
    node = DemoNode()
    code = 1
    try:
        code = node.run()
        if code != 0:
            node.finish_act_recording(False)
    except Exception as exc:
        node.log(f"EXCEPTION: {exc}")
        node.finish_act_recording(False)
        raise
    finally:
        node.log_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
