"""Gazebo 仿真机械臂：把网页官方 JSON 协议转成 D1-550 关节指令。

映射（网页约定 -> URDF / Gazebo）：
  J0 angle0 度 -> Joint1。URDF 轴为 (0, 0, -1)，正角度绕该轴转动，
      与官方 D1-550 模型一致。仿真侧保持 URDF 原生符号，使位姿与真机
      所用同一套 URDF 对齐。若日后标定发现电机方向相反，把 JOINT_SIGNS[0] 改为 -1。
  J1 angle1 度 -> Joint2，轴 (0, 1, 0)，符号 +1
  J2 angle2 度 -> Joint3，轴 (0, 1, 0)，符号 +1
  J3 angle3 度 -> Joint4，轴 (1, 0, 0)，符号 +1
  J4 angle4 度 -> Joint5，轴 (0, 1, 0)，符号 +1
  J5 angle5 度 -> Joint6，轴 (1, 0, 0)，符号 +1
  J6 angle6 夹爪开度 0-65 mm -> Joint_L 与 Joint_R 各张开一半：
      finger_m = clamp(angle6_mm / 1000 / 2, 0, 0.033)

指令仍走网页协议；仿真内部发布 /d1_550/set_joint_trajectory，
并从 /joint_states 读回角度，按真机相同 JSON 反馈给网页。
使能/上电在仿真中只做运动门控，但仍返回接收/执行应答。
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time

JOINT_LIMITS = [(-135, 135), (-90, 90), (-90, 90), (-135, 135), (-90, 90), (-135, 135), (0, 65)]
NUM_JOINTS = 7
TICK_HZ = 10
TRAJ_TOPIC = "/d1_550/set_joint_trajectory"
STATE_TOPIC = "/joint_states"

ARM_JOINTS = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
FINGER_JOINTS = ["Joint_L", "Joint_R"]
ALL_JOINTS = ARM_JOINTS + FINGER_JOINTS
# Sign applied when converting web degrees -> URDF radians (and inverse on feedback).
JOINT_SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
FINGER_MAX_M = 0.033
ARRIVE_DEG = 1.5
ARRIVE_MM = 1.5


class SimArm:
    def __init__(self, publish):
        self._publish = publish
        self._lock = threading.Lock()
        self.power = True
        self.enable = False
        self.joint_enable = [False] * NUM_JOINTS
        self.angles = [0.0] * NUM_JOINTS
        self.targets = [0.0] * NUM_JOINTS
        self._moving = False
        self._have_state = False
        self._node = None
        self._executor = None
        self._traj_pub = None
        self._stop = threading.Event()
        self._streaming = False

        self._start_ros()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def start_streaming(self):
        self._streaming = True

    def wait_ready(self, timeout: float = 4.0) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline and not self._stop.is_set():
            with self._lock:
                if self._have_state:
                    return True
            time.sleep(0.05)
        return False

    def _ensure_ros_paths(self):
        pyver = f"python{sys.version_info.major}.{sys.version_info.minor}"
        extras = [
            f"/opt/ros/humble/lib/{pyver}/site-packages",
            "/opt/ros/humble/local/lib/python3.10/dist-packages",
            os.path.join(os.environ.get("D1_WS", "/home/wangjunjie/d1_ws"),
                         "install", "d1_550_description", "lib", pyver, "site-packages"),
        ]
        for path in extras:
            if os.path.isdir(path) and path not in sys.path:
                sys.path.append(path)
        lib_dirs = [
            "/opt/ros/humble/lib",
            "/opt/ros/humble/lib/x86_64-linux-gnu",
            "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
        ]
        current = os.environ.get("LD_LIBRARY_PATH", "")
        parts = [p for p in current.split(":") if p]
        for path in lib_dirs:
            if os.path.isdir(path) and path not in parts:
                parts.insert(0, path)
        os.environ["LD_LIBRARY_PATH"] = ":".join(parts)

    def _start_ros(self):
        self._ensure_ros_paths()
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            from trajectory_msgs.msg import JointTrajectory
        except ImportError as exc:
            raise RuntimeError(
                "仿真模式需要 ROS 2 Humble。请先 source /opt/ros/humble/setup.bash "
                "以及 /home/wangjunjie/d1_ws/install/setup.bash"
            ) from exc

        if not rclpy.ok():
            rclpy.init(args=None)

        node = Node("d1_web_sim_arm")
        self._traj_pub = node.create_publisher(JointTrajectory, TRAJ_TOPIC, 10)
        node.create_subscription(JointState, STATE_TOPIC, self._on_joint_state, 10)
        self._node = node
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        threading.Thread(target=self._executor.spin, daemon=True).start()
        self._JointTrajectory = JointTrajectory

    def _on_joint_state(self, msg):
        name_to_pos = {n: p for n, p in zip(msg.name, msg.position)}
        if not all(j in name_to_pos for j in ALL_JOINTS):
            return
        web = [0.0] * NUM_JOINTS
        for i, joint in enumerate(ARM_JOINTS):
            web[i] = JOINT_SIGNS[i] * math.degrees(name_to_pos[joint])
        finger = 0.5 * (name_to_pos["Joint_L"] + name_to_pos["Joint_R"])
        web[6] = max(0.0, min(65.0, finger * 2.0 * 1000.0))
        with self._lock:
            self.angles = web
            self._have_state = True

    def handle_command(self, cmd: dict):
        funcode = cmd.get("funcode")
        data = cmd.get("data") or {}
        ok = isinstance(funcode, int) and funcode in (1, 2, 4, 5, 6, 7)
        if not ok:
            self._ack_recv(0)
            return
        self._ack_recv(1)

        send_traj = False
        with self._lock:
            if funcode == 1:
                jid = int(data.get("id", -1))
                angle = float(data.get("angle", 0))
                if 0 <= jid < NUM_JOINTS and self._can_move():
                    self.targets[jid] = self._clamp(jid, angle)
                    self._moving = True
                    send_traj = True
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 2:
                if self._can_move():
                    for i in range(NUM_JOINTS):
                        key = f"angle{i}"
                        if key in data:
                            self.targets[i] = self._clamp(i, float(data[key]))
                    self._moving = True
                    send_traj = True
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 4:
                jid = int(data.get("id", -1))
                mode = int(data.get("mode", 0))
                if 0 <= jid < NUM_JOINTS and self.power:
                    self.joint_enable[jid] = (mode == 1)
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 5:
                if self.power:
                    self.enable = (int(data.get("mode", 0)) == 1)
                    self.joint_enable = [self.enable] * NUM_JOINTS
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 6:
                self.power = (int(data.get("power", 0)) == 1)
                if not self.power:
                    self.enable = False
                    self.joint_enable = [False] * NUM_JOINTS
                    self._moving = False
            elif funcode == 7:
                if self._can_move():
                    self.targets = [0.0] * NUM_JOINTS
                    self._moving = True
                    send_traj = True
                else:
                    self._ack_exec(0)
                    return
            delay_ms = 0
            if isinstance(data, dict) and "delay_ms" in data:
                try:
                    delay_ms = int(data.get("delay_ms") or 0)
                except (TypeError, ValueError):
                    delay_ms = 0
            targets = list(self.targets)

        if send_traj:
            self._publish_trajectory(targets, delay_ms)
        if funcode in (4, 5, 6):
            self._ack_exec(1)

    def close(self):
        self._stop.set()
        self._streaming = False
        try:
            if self._thread is not None:
                self._thread.join(timeout=1.5)
        except Exception:
            pass
        try:
            if self._executor is not None:
                self._executor.shutdown()
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            pass
        self._executor = None
        self._node = None
        self._traj_pub = None

    def _can_move(self):
        return self.power and self.enable

    @staticmethod
    def _clamp(jid, angle):
        lo, hi = JOINT_LIMITS[jid]
        return max(lo, min(hi, angle))

    def _web_to_urdf(self, angles):
        positions = []
        for i in range(6):
            positions.append(JOINT_SIGNS[i] * math.radians(angles[i]))
        opening_m = max(0.0, min(0.065, float(angles[6]) / 1000.0))
        finger = max(0.0, min(FINGER_MAX_M, opening_m / 2.0))
        positions.extend([finger, finger])
        return positions

    def _publish_trajectory(self, angles, delay_ms):
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        traj = self._JointTrajectory()
        # gazebo_ros_joint_pose_trajectory requires header.frame_id as a model link.
        traj.header.frame_id = "world"
        traj.joint_names = list(ALL_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = self._web_to_urdf(angles)
        # Protocol often sends delay_ms=0; use a short visible interpolation.
        duration_s = max(0.3, delay_ms / 1000.0) if delay_ms > 0 else 0.4
        sec = int(duration_s)
        nsec = int((duration_s - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nsec)
        traj.points = [point]
        if self._traj_pub is not None:
            self._traj_pub.publish(traj)

    def _ack_recv(self, status):
        self._publish(json.dumps({"seq": 10, "address": 3, "funcode": 1,
                                  "data": {"recv_status": status}}))

    def _ack_exec(self, status):
        self._publish(json.dumps({"seq": 10, "address": 3, "funcode": 2,
                                  "data": {"exec_status": status}}))

    def _arrived(self, angles, targets):
        for i in range(6):
            if abs(angles[i] - targets[i]) > ARRIVE_DEG:
                return False
        return abs(angles[6] - targets[6]) <= ARRIVE_MM

    def _loop(self):
        dt = 1.0 / TICK_HZ
        while not self._stop.is_set():
            time.sleep(dt)
            if self._stop.is_set():
                break
            finished = False
            with self._lock:
                if self._moving and self._have_state and self._arrived(self.angles, self.targets):
                    self._moving = False
                    finished = True
                angles = [round(a, 2) for a in self.angles]
                status = {"enable_status": 1 if self.enable else 0,
                          "power_status": 1 if self.power else 0,
                          "error_status": 1}
            if not self._streaming:
                continue
            if finished:
                self._ack_exec(1)
            self._publish(json.dumps({
                "seq": 10, "address": 2, "funcode": 1,
                "data": {f"angle{i}": angles[i] for i in range(NUM_JOINTS)}}))
            self._publish(json.dumps({"seq": 10, "address": 2, "funcode": 3, "data": status}))
