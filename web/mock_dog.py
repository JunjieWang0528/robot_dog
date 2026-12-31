"""Mock Go2 高层运控：模拟 sport_client 指令与 sportmodestate 反馈。"""
import json
import math
import threading
import time

MODE_NAMES = {
    100: "灵动", 1001: "阻尼", 1002: "站立锁定", 1004: "蹲下",
    1006: "特技动作", 1007: "坐下", 1008: "前跳", 1009: "扑人",
    1013: "平衡站立", 1015: "常规行走", 1016: "常规跑步", 1017: "常规续航",
    1091: "摆姿势", 2007: "闪避", 2008: "并腿跑", 2009: "跳跃跑",
    2010: "经典", 2011: "倒立", 2012: "前空翻", 2013: "后空翻",
    2014: "左空翻", 2016: "交叉步", 2017: "直立",
}

ACTION_MODE = {
    "Damp": 1001, "BalanceStand": 1013, "StopMove": 1013, "StandUp": 1002,
    "StandDown": 1004, "RecoveryStand": 1013, "Sit": 1007, "RiseSit": 1013,
    "FreeWalk": 100, "ClassicWalk": 2010, "StaticWalk": 1015, "TrotRun": 1016,
    "EconomicGait": 1017, "FreeBound": 2008, "FreeJump": 2009, "FreeAvoid": 2007,
    "WalkUpright": 2017, "CrossStep": 2016, "HandStand": 2011,
    "Hello": 1006, "Stretch": 1006, "Content": 1006, "Heart": 1006,
    "Pose": 1091, "Scrape": 1006, "FrontFlip": 2012, "FrontJump": 1008,
    "FrontPounce": 1009, "Dance1": 1006, "Dance2": 1006, "LeftFlip": 2014,
    "BackFlip": 2013,
}


class MockDog:
    def __init__(self, publish):
        self._publish = publish
        self._lock = threading.Lock()
        self.mode = 1001  # 阻尼
        self.speed_level = 0
        self.vx = self.vy = self.vyaw = 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.pos = [0.0, 0.0, 0.33]
        self.battery = 86
        self.power_v = 28.4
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
        cmd = msg.get("cmd")
        args = msg.get("args") or {}
        with self._lock:
            if cmd == "Move":
                self.vx = max(-2.5, min(3.8, float(args.get("vx", 0))))
                self.vy = max(-1.0, min(1.0, float(args.get("vy", 0))))
                self.vyaw = max(-4.0, min(4.0, float(args.get("vyaw", 0))))
                if self.mode in (1001, 1002, 1004, 1007):
                    self.mode = 1013
            elif cmd == "Euler":
                self.roll = max(-0.75, min(0.75, float(args.get("roll", 0))))
                self.pitch = max(-0.75, min(0.75, float(args.get("pitch", 0))))
                self.yaw = max(-0.6, min(0.6, float(args.get("yaw", 0))))
            elif cmd == "SpeedLevel":
                self.speed_level = int(args.get("level", 0))
            elif cmd == "StopMove":
                self.vx = self.vy = self.vyaw = 0.0
            elif cmd in ACTION_MODE:
                flag = args.get("flag")
                if flag is False and cmd in (
                    "FreeBound", "FreeJump", "FreeAvoid", "WalkUpright",
                    "CrossStep", "HandStand", "ClassicWalk", "Pose",
                ):
                    self.mode = 100
                else:
                    self.mode = ACTION_MODE[cmd]
                if cmd in ("Damp", "StandDown", "Sit", "StopMove"):
                    self.vx = self.vy = self.vyaw = 0.0
            else:
                self._publish(json.dumps({
                    "type": "dog", "event": "error",
                    "message": f"未知指令: {cmd}"}))
                return
        self._publish(json.dumps({
            "type": "dog", "event": "ack", "cmd": cmd, "ok": True}))

    def _loop(self):
        dt = 0.05
        while not self._stop.is_set():
            time.sleep(dt)
            if self._stop.is_set() or not self._live:
                continue
            with self._lock:
                # 简易积分：在站立/行走类模式下更新位置
                if self.mode not in (1001, 1002, 1004, 1007):
                    c, s = math.cos(self.pos[2] * 0), math.sin(0)  # body yaw simplified
                    yaw = self.yaw
                    self.pos[0] += (self.vx * math.cos(yaw) - self.vy * math.sin(yaw)) * dt
                    self.pos[1] += (self.vx * math.sin(yaw) + self.vy * math.cos(yaw)) * dt
                    self.yaw += self.vyaw * dt * 0.2
                    self.yaw = max(-0.6, min(0.6, self.yaw))
                state = {
                    "type": "dog",
                    "event": "state",
                    "mode": self.mode,
                    "mode_name": MODE_NAMES.get(self.mode, str(self.mode)),
                    "speed_level": self.speed_level,
                    "velocity": [round(self.vx, 3), round(self.vy, 3), round(self.vyaw, 3)],
                    "position": [round(self.pos[0], 3), round(self.pos[1], 3), round(self.pos[2], 3)],
                    "rpy": [round(self.roll, 3), round(self.pitch, 3), round(self.yaw, 3)],
                    "body_height": round(self.pos[2], 3),
                    "battery": self.battery,
                    "power_v": self.power_v,
                }
            self._publish(json.dumps(state))
