"""Mock D1 机械臂：模拟官方服务的指令处理与 10Hz 反馈。

指令协议与真机一致（见宇树 D1 机械臂服务接口文档）：
  请求  {"seq":N,"address":1,"funcode":F,"data":{...}}
  反馈  {"seq":10,"address":2,"funcode":1|3|4,...}   周期状态/角度反馈
        {"seq":10,"address":3,"funcode":1|2,...}     接收/执行应答
"""
import json
import threading
import time

# 各关节量程（度），J6 为夹爪行程 0-65mm
JOINT_LIMITS = [(-135, 135), (-90, 90), (-90, 90), (-135, 135), (-90, 90), (-135, 135), (0, 65)]
NUM_JOINTS = 7
TICK_HZ = 10
MAX_SPEED_DEG_S = 45.0  # 模拟关节最大角速度


class MockArm:
    def __init__(self, publish):
        """publish: callable(str)，把反馈 JSON 字符串发出去（相当于 rt/arm_Feedback）。"""
        self._publish = publish
        self._lock = threading.Lock()
        self.power = True               # 电机供电
        self.enable = False             # 全关节使能
        self.joint_enable = [False] * NUM_JOINTS
        self.angles = [0.0] * NUM_JOINTS
        self.targets = [0.0] * NUM_JOINTS
        self._moving = False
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

    # ------------------------------------------------------------------ 指令入口
    def handle_command(self, cmd: dict):
        funcode = cmd.get("funcode")
        data = cmd.get("data") or {}
        ok = isinstance(funcode, int) and funcode in (1, 2, 4, 5, 6, 7)
        if not ok:
            self._ack_recv(0)
            return
        self._ack_recv(1)

        with self._lock:
            if funcode == 1:      # 单关节角度
                jid = int(data.get("id", -1))
                angle = float(data.get("angle", 0))
                if 0 <= jid < NUM_JOINTS and self._can_move():
                    self.targets[jid] = self._clamp(jid, angle)
                    self._moving = True
                    self._ack_exec_later = True
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 2:    # 全关节角度
                if self._can_move():
                    for i in range(NUM_JOINTS):
                        key = f"angle{i}"
                        if key in data:
                            self.targets[i] = self._clamp(i, float(data[key]))
                    self._moving = True
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 4:    # 单关节使能/卸力
                jid = int(data.get("id", -1))
                mode = int(data.get("mode", 0))
                if 0 <= jid < NUM_JOINTS and self.power:
                    self.joint_enable[jid] = (mode == 1)
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 5:    # 全关节使能/卸力
                if self.power:
                    self.enable = (int(data.get("mode", 0)) == 1)
                    self.joint_enable = [self.enable] * NUM_JOINTS
                else:
                    self._ack_exec(0)
                    return
            elif funcode == 6:    # 电机供电开关（可用于急停）
                self.power = (int(data.get("power", 0)) == 1)
                if not self.power:
                    self.enable = False
                    self.joint_enable = [False] * NUM_JOINTS
                    self._moving = False
            elif funcode == 7:    # 回零
                if self._can_move():
                    self.targets = [0.0] * NUM_JOINTS
                    self._moving = True
                else:
                    self._ack_exec(0)
                    return
        # 非运动类指令立即给执行应答；运动类等到位后给
        if funcode in (4, 5, 6):
            self._ack_exec(1)

    # ------------------------------------------------------------------ 内部
    def _can_move(self):
        return self.power and self.enable

    @staticmethod
    def _clamp(jid, angle):
        lo, hi = JOINT_LIMITS[jid]
        return max(lo, min(hi, angle))

    def _ack_recv(self, status):
        self._publish(json.dumps({"seq": 10, "address": 3, "funcode": 1,
                                  "data": {"recv_status": status}}))

    def _ack_exec(self, status):
        self._publish(json.dumps({"seq": 10, "address": 3, "funcode": 2,
                                  "data": {"exec_status": status}}))

    def _loop(self):
        dt = 1.0 / TICK_HZ
        step = MAX_SPEED_DEG_S * dt
        while not self._stop.is_set():
            time.sleep(dt)
            if self._stop.is_set() or not self._live:
                continue
            finished = False
            with self._lock:
                if self._moving:
                    done = True
                    for i in range(NUM_JOINTS):
                        diff = self.targets[i] - self.angles[i]
                        if abs(diff) <= step:
                            self.angles[i] = self.targets[i]
                        else:
                            self.angles[i] += step if diff > 0 else -step
                            done = False
                    if done:
                        self._moving = False
                        finished = True
                angles = [round(a, 2) for a in self.angles]
                status = {"enable_status": 1 if self.enable else 0,
                          "power_status": 1 if self.power else 0,
                          "error_status": 1}
            if finished:
                self._ack_exec(1)
            # 10Hz 关节角度反馈
            self._publish(json.dumps({
                "seq": 10, "address": 2, "funcode": 1,
                "data": {f"angle{i}": angles[i] for i in range(NUM_JOINTS)}}))
            # 10Hz 状态反馈
            self._publish(json.dumps({"seq": 10, "address": 2, "funcode": 3, "data": status}))
