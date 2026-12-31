#!/usr/bin/env python3
"""D1 机械臂 Web 控制服务（零第三方依赖）。

用法：
  python3 server.py                 # Mock 模式（默认，无需机械臂）
  python3 server.py --sim           # 仿真模式，经 ROS 2 控制 Gazebo 中的 D1-550
  python3 server.py --real eth0     # 真实模式，连接机械臂与机器狗（启动时不发运动指令）
  python3 server.py --port 8080

浏览器与后端之间走 WebSocket，报文与 D1 官方 rt/arm_Command /
rt/arm_Feedback 协议完全一致，切仿真或真机时前端零改动。
"""
import argparse
import base64
import hashlib
import json
import os
import struct
import subprocess
import threading
import time
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

_clients = set()
_clients_lock = threading.Lock()
MODE_LABELS = {"mock": "Mock 模式", "sim": "仿真模式", "real": "真实设备"}
_recorder = None


def broadcast(text: str):
    recorder = _recorder
    if recorder is not None:
        recorder.on_feedback_text(text)
    with _clients_lock:
        dead = [c for c in _clients if not c.send(text)]
        for c in dead:
            _clients.discard(c)


# ---------------------------------------------------------------------- WebSocket
class WSConn:
    """最小 RFC6455 实现：文本帧收发。"""

    def __init__(self, sock):
        self.sock = sock
        self.alive = True
        self._send_lock = threading.Lock()

    def send(self, text: str) -> bool:
        if not self.alive:
            return False
        payload = text.encode()
        header = bytearray([0x81])
        n = len(payload)
        if n < 126:
            header.append(n)
        elif n < 65536:
            header += bytes([126]) + struct.pack(">H", n)
        else:
            header += bytes([127]) + struct.pack(">Q", n)
        try:
            with self._send_lock:
                self.sock.sendall(bytes(header) + payload)
            return True
        except OSError:
            self.alive = False
            return False

    def _read_exact(self, n: int) -> bytes:
        buf = b""
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError
            buf += chunk
        return buf

    def recv(self) -> str:
        while True:
            b1, b2 = self._read_exact(2)
            opcode = b1 & 0x0F
            masked = b2 & 0x80
            length = b2 & 0x7F
            if length == 126:
                length = struct.unpack(">H", self._read_exact(2))[0]
            elif length == 127:
                length = struct.unpack(">Q", self._read_exact(8))[0]
            mask = self._read_exact(4) if masked else b"\x00" * 4
            payload = bytearray(self._read_exact(length))
            for i in range(length):
                payload[i] ^= mask[i % 4]
            if opcode == 0x8:
                raise ConnectionError
            if opcode == 0x9:  # ping -> pong
                self.sock.sendall(b"\x8a\x00")
                continue
            if opcode == 0x1:
                return payload.decode("utf-8", "replace")

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------------- 桥接层
class MockBridge:
    name = "mock"

    def __init__(self):
        from mock_arm import MockArm
        from mock_dog import MockDog
        self.arm = MockArm(broadcast)
        self.dog = MockDog(broadcast)
        self.slam = None

    def start(self):
        self.arm.start()
        self.dog.start()

    def send(self, cmd: dict):
        # 机器狗: {"type":"dog","cmd":"Move","args":{...}}
        # 建图导航: {"type":"slam","api_id":1102,"data":{...}}
        # 机械臂: 官方 JSON（含 address/funcode）或 {"type":"arm",...}
        if cmd.get("type") == "dog":
            self.dog.handle(cmd)
        elif cmd.get("type") == "slam":
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "建图导航已关闭：激光雷达不可用"}, ensure_ascii=False))
        elif "address" in cmd and "funcode" in cmd:
            self.arm.handle_command(cmd)
        elif cmd.get("type") == "arm":
            self.arm.handle_command({k: v for k, v in cmd.items() if k != "type"})
        else:
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "无法识别的报文"}))

    def close(self):
        self.arm.close()
        self.dog.close()
        if self.slam:
            self.slam.close()


class RealBridge:
    """真实设备：dds_bridge 控机械臂，go2_sport_bridge 控机器狗。启动时不发送运动指令。"""

    name = "real"

    def __init__(self, nic: str | None, require_feedback: bool = False,
                 feedback_timeout: float = 3.0):
        nic = (nic or "").strip() or None
        if nic and not os.path.exists(os.path.join("/sys/class/net", nic)):
            raise RuntimeError(f"网卡 {nic} 不存在，无法连接真实设备。")
        self.nic = nic or ""
        self._ready = False
        self._got_feedback = threading.Event()
        self._closed = False
        self.proc = None
        self.dog_proc = None
        self._stderr_chunks = []
        self._dog_stderr_chunks = []

        self.proc = self._spawn("dds_bridge", nic, "未找到 dds_bridge，无法连接真实机械臂。请先编译 D1_SDK/build。")
        self.dog_proc = self._spawn("go2_sport_bridge", nic, "未找到 go2_sport_bridge，无法连接真实机器狗。请先编译 D1_SDK/build。")

        threading.Thread(target=self._reader, args=(self.proc, True), daemon=True).start()
        threading.Thread(target=self._reader, args=(self.dog_proc, False), daemon=True).start()
        threading.Thread(target=self._err_reader, args=(self.proc, self._stderr_chunks), daemon=True).start()
        threading.Thread(target=self._err_reader, args=(self.dog_proc, self._dog_stderr_chunks), daemon=True).start()

        self._assert_alive(self.proc, nic, "dds_bridge")
        self._assert_alive(self.dog_proc, nic, "go2_sport_bridge")

        if require_feedback:
            if not self._got_feedback.wait(feedback_timeout):
                alive = self.proc.poll() is None
                err = self._stderr_text()
                self.close()
                if not alive:
                    raise RuntimeError(self._fail_message(nic, err, "dds_bridge"))
                raise RuntimeError(
                    "未收到真实机械臂反馈，请确认机械臂已上电、网线已连接，且网卡正确。"
                    "未切换到真实设备。")
            if self.proc.poll() is not None:
                err = self._stderr_text()
                self.close()
                raise RuntimeError(self._fail_message(nic, err, "dds_bridge"))

    def _spawn(self, name: str, nic, missing: str):
        exe = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", name))
        if not os.path.isfile(exe) or not os.access(exe, os.X_OK):
            raise RuntimeError(missing)
        cmd = [exe] + ([nic] if nic else [])
        try:
            return subprocess.Popen(
                cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, text=True, bufsize=1)
        except OSError as exc:
            raise RuntimeError(f"{name} 无法启动：{exc}") from exc

    def _assert_alive(self, proc, nic, name: str):
        deadline = time.time() + 0.6
        while time.time() < deadline:
            if proc.poll() is not None:
                err = "".join(self._dog_stderr_chunks if name.startswith("go2") else self._stderr_chunks)
                self.close()
                raise RuntimeError(self._fail_message(nic, err, name))
            time.sleep(0.05)
        if proc.poll() is not None:
            err = "".join(self._dog_stderr_chunks if name.startswith("go2") else self._stderr_chunks)
            self.close()
            raise RuntimeError(self._fail_message(nic, err, name))

    def enable_broadcast(self):
        self._ready = True

    def _fail_message(self, nic, err: str, name: str = "dds_bridge") -> str:
        detail = (err or "").strip().splitlines()
        hint = detail[0] if detail else f"{name} 已退出"
        nic_txt = nic or "DDS 默认"
        return f"真实设备桥接启动失败（{name}，网卡 {nic_txt}）：{hint}"

    def _stderr_text(self) -> str:
        return "".join(self._stderr_chunks)[-800:]

    def _err_reader(self, proc, chunks):
        try:
            for line in proc.stderr:
                chunks.append(line)
                if len(chunks) > 40:
                    del chunks[:-20]
        except Exception:
            pass

    def _reader(self, proc, is_arm: bool):
        try:
            for line in proc.stdout:
                line = line.strip()
                if not line:
                    continue
                if is_arm:
                    self._got_feedback.set()
                if self._ready:
                    broadcast(line)
        except Exception:
            pass

    def send(self, cmd: dict):
        if self._closed:
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "真实设备桥接已断开"}))
            return
        if cmd.get("type") == "dog":
            self._write(self.dog_proc, cmd, "真实机器狗桥接已断开")
            return
        if cmd.get("type") == "slam":
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "建图导航已关闭：激光雷达不可用"}, ensure_ascii=False))
            return
        self._write(self.proc, cmd, "真实机械臂桥接已断开")

    def _write(self, proc, cmd: dict, err: str):
        if proc is None or proc.poll() is not None or proc.stdin is None:
            broadcast(json.dumps({"type": "sys", "event": "error", "message": err}, ensure_ascii=False))
            return
        proc.stdin.write(json.dumps(cmd, separators=(",", ":")) + "\n")
        proc.stdin.flush()

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._ready = False
        for proc in (self.proc, self.dog_proc):
            if proc is None:
                continue
            try:
                if proc.stdin:
                    proc.stdin.close()
            except OSError:
                pass
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.kill()


class SimBridge:
    """仿真模式：网页协议不变，关节指令发到 Gazebo，反馈从 /joint_states 读回。"""

    name = "sim"

    def __init__(self):
        from sim_arm import SimArm
        self.arm = SimArm(broadcast)
        self.dog = None
        self.slam = None
        if not self.arm.wait_ready(5.0):
            self.close()
            raise RuntimeError(
                "仿真未运行：未收到 Gazebo 关节状态（/joint_states）。请先启动仿真。")

    def start(self):
        from mock_dog import MockDog
        if self.dog is None:
            self.dog = MockDog(broadcast)
        self.arm.start_streaming()
        self.dog.start()

    def send(self, cmd: dict):
        if cmd.get("type") == "dog":
            if self.dog:
                self.dog.handle(cmd)
        elif cmd.get("type") == "slam":
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "建图导航已关闭：激光雷达不可用"}, ensure_ascii=False))
        elif "address" in cmd and "funcode" in cmd:
            self.arm.handle_command(cmd)
        elif cmd.get("type") == "arm":
            self.arm.handle_command({k: v for k, v in cmd.items() if k != "type"})
        else:
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "无法识别的报文"}))

    def close(self):
        self.arm.close()
        if self.dog:
            self.dog.close()
        if self.slam:
            self.slam.close()


# ---------------------------------------------------------------------- HTTP
class Handler(SimpleHTTPRequestHandler):
    # WebSocket 升级必须是 HTTP/1.1，默认 HTTP/1.0 会被浏览器拒绝
    protocol_version = "HTTP/1.1"

    def __init__(self, *a, **kw):
        super().__init__(*a, directory=STATIC_DIR, **kw)

    def log_message(self, *a):
        pass

    def do_GET(self):
        upgrade = self.headers.get("Upgrade", "").lower()
        if self.path.startswith("/ws") and upgrade == "websocket":
            self._websocket()
            return
        path = self.path.split("?", 1)[0]
        if path == "/api/mode":
            with self.server.bridge_lock:
                payload = {
                    "ok": True,
                    "mode": self.server.bridge.name,
                    "nic": getattr(self.server, "nic", "") or "",
                }
            self._json(payload)
            return
        if path == "/api/camera.jpg":
            jpeg = self.server.recorder.preview_jpeg()
            if not jpeg:
                self.send_error(503, "Camera frame not ready")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(jpeg)))
            self.end_headers()
            self.wfile.write(jpeg)
            return
        if path == "/api/record":
            self._json(self.server.recorder.status())
            return
        super().do_GET()

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = 0
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except json.JSONDecodeError:
            self._json({"ok": False, "message": "请求格式无效"}, status=400)
            return
        if path == "/api/mode":
            mode = str(body.get("mode") or "").strip()
            nic = body.get("nic")
            nic = "" if nic is None else str(nic).strip()
            ok, current, message = switch_mode(self.server, mode, nic)
            self._json({"ok": ok, "mode": current, "nic": getattr(self.server, "nic", "") or "",
                        "message": message}, status=200 if ok else 409)
            return
        if path == "/api/record/start":
            if self.server.recorder.status().get("recording"):
                self._json(self.server.recorder.status())
                return
            self._json(self.server.recorder.start())
            return
        if path == "/api/record/stop":
            keep = bool(body.get("keep", True))
            success = bool(body.get("success", True))
            self._json(self.server.recorder.stop(keep=keep, success=success))
            return
        self.send_error(404, "Not Found")

    def _json(self, obj, status=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _websocket(self):
        key = self.headers.get("Sec-WebSocket-Key", "")
        accept = base64.b64encode(hashlib.sha1((key + WS_MAGIC).encode()).digest()).decode()
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        try:
            self.wfile.flush()
        except Exception:
            pass

        # 握手后接管底层 socket，禁止 HTTP 层再关闭连接
        self.close_connection = True
        conn = WSConn(self.connection)
        with _clients_lock:
            _clients.add(conn)
        try:
            while True:
                msg = conn.recv()
                try:
                    cmd = json.loads(msg)
                except json.JSONDecodeError:
                    continue
                self.server.recorder.on_command(cmd)
                with self.server.bridge_lock:
                    self.server.bridge.send(cmd)
        except (ConnectionError, OSError):
            pass
        finally:
            conn.close()
            with _clients_lock:
                _clients.discard(conn)


def switch_mode(server, mode: str, nic: str):
    if mode not in MODE_LABELS:
        with server.bridge_lock:
            current = server.bridge.name
        return False, current, "未知模式，请选择仿真模式、真实设备或 Mock。"

    with server.switch_lock:
        with server.bridge_lock:
            old = server.bridge
            current = old.name
            current_nic = getattr(server, "nic", "") or ""
        if current == mode and (mode != "real" or nic == current_nic):
            return True, current, f"当前已是{MODE_LABELS[mode]}"
        if server.recorder.status().get("recording"):
            return False, current, "正在录制训练数据，请先停止录制再切换模式。"

        try:
            if mode == "mock":
                new_bridge = MockBridge()
            elif mode == "sim":
                new_bridge = SimBridge()
            else:
                # 只启动桥接并等待反馈，绝不向真实机械臂发送运动指令
                new_bridge = RealBridge(nic or None, require_feedback=True)
        except Exception as exc:
            prev = MODE_LABELS.get(current, current)
            msg = str(exc).strip() or "切换失败"
            if "仍保持" not in msg:
                msg = f"{msg} 仍保持{prev}。"
            return False, current, msg

        with server.bridge_lock:
            server.bridge = new_bridge
            server.nic = nic if mode == "real" else ""
            if hasattr(new_bridge, "start"):
                new_bridge.start()
            if hasattr(new_bridge, "enable_broadcast"):
                new_bridge.enable_broadcast()
        server.recorder.start_sources(mode, nic if mode == "real" else "")
        try:
            old.close()
        except Exception:
            pass

        message = f"已切换到{MODE_LABELS[mode]}"
        if mode == "real":
            message += f"（网卡 {nic or 'DDS 默认'}，仅切换指令目标，不会自动运动）"
        broadcast(json.dumps({"type": "sys", "event": "mode",
                              "mode": mode, "message": message}, ensure_ascii=False))
        print(f"[server] {message}")
        return True, mode, message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", metavar="NIC", nargs="?", const="", default=None,
                    help="连接真实机械臂，可指定网卡名，如 --real eth0")
    ap.add_argument("--sim", action="store_true",
                    help="仿真模式，控制 Gazebo 中的 D1-550（需先启动仿真）")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    if args.sim and args.real is not None:
        ap.error("--sim 与 --real 不能同时使用")

    nic = ""
    if args.real is not None:
        nic = args.real or ""
        bridge = RealBridge(nic or None, require_feedback=False)
        bridge.enable_broadcast()
        print(f"[server] 真实模式，网卡: {nic or '默认'}（未向机器狗发送运动指令）")
        mode = "real"
    elif args.sim:
        bridge = SimBridge()
        bridge.start()
        print("[server] 仿真模式（Gazebo / RViz）")
        mode = "sim"
    else:
        bridge = MockBridge()
        bridge.start()
        print("[server] Mock 模式（模拟机械臂）")
        mode = "mock"

    from recorder import EpisodeRecorder
    global _recorder
    recorder = EpisodeRecorder(os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings"))
    recorder.start_sources(mode, nic)
    _recorder = recorder

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.bridge = bridge
    server.nic = nic
    server.recorder = recorder
    server.bridge_lock = threading.Lock()
    server.switch_lock = threading.Lock()
    server.daemon_threads = True
    print(f"[server] 打开浏览器访问  http://localhost:{args.port}")
    print(f"[server] 训练数据目录  {recorder.root_dir}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        recorder.close()
        server.bridge.close()
        _recorder = None


if __name__ == "__main__":
    main()
