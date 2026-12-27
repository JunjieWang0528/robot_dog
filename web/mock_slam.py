"""Mock Go2 SLAM/导航服务（slam_operate）。

对齐官方 API：
  1801 开始建图  1802 结束建图  1804 初始化位姿
  1102 位姿导航  1201 暂停  1202 恢复  1901 关闭 SLAM
"""
import json
import math
import threading
import time


def _ok(api_id, info="", data=None):
    return {
        "type": "slam", "event": "ack", "api_id": api_id,
        "succeed": True, "errorCode": 0, "info": info, "data": data or {},
    }


def _fail(api_id, code, info):
    return {
        "type": "slam", "event": "ack", "api_id": api_id,
        "succeed": False, "errorCode": code, "info": info, "data": {},
    }


class MockSlam:
    def __init__(self, publish):
        self._publish = publish
        self._lock = threading.Lock()
        self.phase = "idle"          # idle | mapping | ready | navigating | paused
        self.map_path = ""
        self.pose = {"x": 0.0, "y": 0.0, "z": 0.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0, "q_w": 1.0}
        self.target = None
        self.nav_mode = 1
        self.nav_speed = 0.5
        self.progress = 0.0
        self.is_arrived = False
        self.start_pose = None
        self._stop = threading.Event()
        self._live = False
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def start(self):
        self._live = True

    def close(self):
        self._stop.set()
        self._live = False
        self._thread.join(timeout=1.0)

    def handle(self, msg: dict):
        api_id = int(msg.get("api_id", 0))
        data = msg.get("data") or {}
        with self._lock:
            if api_id == 1801:  # 开始建图
                if self.phase == "navigating":
                    self._publish(json.dumps(_fail(api_id, 1, "导航中无法建图")))
                    return
                self.phase = "mapping"
                self.map_path = ""
                self.is_arrived = False
                self.target = None
                self.progress = 0.0
                self._publish(json.dumps(_ok(api_id, "开始建图")))
            elif api_id == 1802:  # 结束建图
                if self.phase != "mapping":
                    self._publish(json.dumps(_fail(api_id, 1, "当前不在建图")))
                    return
                self.map_path = data.get("address") or "/home/unitree/mock_map.pcd"
                self.phase = "idle"
                self._publish(json.dumps(_ok(api_id, f"地图已保存: {self.map_path}",
                                             {"address": self.map_path})))
            elif api_id == 1804:  # 初始化位姿 / 加载地图
                addr = data.get("address") or self.map_path or "/home/unitree/mock_map.pcd"
                self.map_path = addr
                self.pose = {
                    "x": float(data.get("x", 0)), "y": float(data.get("y", 0)),
                    "z": float(data.get("z", 0)),
                    "q_x": float(data.get("q_x", 0)), "q_y": float(data.get("q_y", 0)),
                    "q_z": float(data.get("q_z", 0)), "q_w": float(data.get("q_w", 1)),
                }
                self.phase = "ready"
                self.target = None
                self.is_arrived = False
                self.progress = 0.0
                self._publish(json.dumps(_ok(api_id, "定位初始化完成", {"address": addr})))
            elif api_id == 1102:  # 位姿导航
                if self.phase not in ("ready", "navigating", "paused"):
                    self._publish(json.dumps(_fail(api_id, 1, "请先初始化位姿(1804)")))
                    return
                tp = data.get("targetPose") or {}
                tx, ty = float(tp.get("x", 0)), float(tp.get("y", 0))
                dist = math.hypot(tx - self.pose["x"], ty - self.pose["y"])
                if dist > 10.0:
                    self._publish(json.dumps(_fail(api_id, 2, f"目标过远 {dist:.2f}m（上限10m）")))
                    return
                self.target = {
                    "x": tx, "y": ty, "z": float(tp.get("z", 0)),
                    "q_x": float(tp.get("q_x", 0)), "q_y": float(tp.get("q_y", 0)),
                    "q_z": float(tp.get("q_z", 0)), "q_w": float(tp.get("q_w", 1)),
                }
                self.nav_mode = int(data.get("mode", 1))
                self.nav_speed = max(0.2, min(1.0, float(data.get("speed", 0.5))))
                self.start_pose = dict(self.pose)
                self.phase = "navigating"
                self.is_arrived = False
                self.progress = 0.0
                self._publish(json.dumps(_ok(api_id, "开始导航")))
            elif api_id == 1201:
                if self.phase != "navigating":
                    self._publish(json.dumps(_fail(api_id, 1, "当前未在导航")))
                    return
                self.phase = "paused"
                self._publish(json.dumps(_ok(api_id, "导航已暂停")))
            elif api_id == 1202:
                if self.phase != "paused":
                    self._publish(json.dumps(_fail(api_id, 1, "当前未暂停")))
                    return
                self.phase = "navigating"
                self._publish(json.dumps(_ok(api_id, "导航已恢复")))
            elif api_id == 1901:
                self.phase = "idle"
                self.target = None
                self.is_arrived = False
                self.progress = 0.0
                self._publish(json.dumps(_ok(api_id, "SLAM 已关闭")))
            else:
                self._publish(json.dumps(_fail(api_id, 404, f"未知 api_id: {api_id}")))

    def _yaw_from_quat(self, q):
        # yaw from quaternion (z,w dominant for planar)
        return math.atan2(2.0 * (q["q_w"] * q["q_z"]), 1.0 - 2.0 * (q["q_z"] * q["q_z"]))

    def _loop(self):
        dt = 0.2
        while not self._stop.is_set():
            time.sleep(dt)
            if self._stop.is_set() or not self._live:
                continue
            with self._lock:
                if self.phase == "navigating" and self.target:
                    dx = self.target["x"] - self.pose["x"]
                    dy = self.target["y"] - self.pose["y"]
                    dist = math.hypot(dx, dy)
                    step = self.nav_speed * dt
                    if dist <= step or dist < 0.05:
                        self.pose["x"] = self.target["x"]
                        self.pose["y"] = self.target["y"]
                        self.pose["q_z"] = self.target["q_z"]
                        self.pose["q_w"] = self.target["q_w"]
                        self.progress = 1.0
                        self.is_arrived = True
                        self.phase = "ready"
                        self._publish(json.dumps({
                            "type": "slam", "event": "task_result",
                            "data": {"is_arrived": True, "targetNodeName": 9999},
                            "info": "已到达目标点",
                        }))
                    else:
                        self.pose["x"] += dx / dist * step
                        self.pose["y"] += dy / dist * step
                        total = math.hypot(
                            self.target["x"] - self.start_pose["x"],
                            self.target["y"] - self.start_pose["y"],
                        ) or 1.0
                        done = total - dist
                        self.progress = max(0.0, min(0.99, done / total))

                info_type = "mapping_info" if self.phase == "mapping" else "pos_info"
                payload = {
                    "type": "slam",
                    "event": "info",
                    "payload": {
                        "type": info_type,
                        "errorCode": 0,
                        "info": self.phase,
                        "data": {
                            "currentPose": dict(self.pose),
                            "pcdName": (self.map_path.rsplit("/", 1)[-1] if self.map_path else ""),
                            "address": self.map_path,
                        },
                    },
                }
                self._publish(json.dumps(payload))

                if self.phase in ("navigating", "paused") and self.target:
                    yaw = self._yaw_from_quat(self.pose)
                    tyaw = self._yaw_from_quat(self.target)
                    ctrl = {
                        "type": "slam",
                        "event": "ctrl",
                        "payload": {
                            "type": "ctrl_info",
                            "errorCode": 0,
                            "info": self.phase,
                            "data": {
                                "is_arrived": self.is_arrived,
                                "startPose": {
                                    "x": self.start_pose["x"], "y": self.start_pose["y"],
                                    "z": 0, "roll": 0, "pitch": 0, "yaw": self._yaw_from_quat(self.start_pose),
                                },
                                "targetPose": {
                                    "x": self.target["x"], "y": self.target["y"],
                                    "z": 0, "roll": 0, "pitch": 0, "yaw": tyaw,
                                },
                                "stateMachine": {
                                    "state": "follow" if self.phase == "navigating" else "pause",
                                    "isPause": self.phase == "paused",
                                    "vx": self.nav_speed if self.phase == "navigating" else 0,
                                    "vy": 0, "vyaw": 0,
                                },
                                "progress": {
                                    "completion_percentage": round(self.progress, 3),
                                },
                            },
                        },
                    }
                    self._publish(json.dumps(ctrl))
