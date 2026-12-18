#!/usr/bin/env python3
"""D1 机械臂 Web 控制服务（零第三方依赖）。

用法：
  python3 server.py                 # Mock 模式（默认，无需机械臂）
  python3 server.py --real eth0     # 真实模式，经 dds_bridge 连接机械臂
  python3 server.py --port 8080

浏览器与后端之间走 WebSocket，报文与 D1 官方 rt/arm_Command /
rt/arm_Feedback 协议完全一致，切真机时前端零改动。
"""
import argparse
import base64
import hashlib
import json
import os
import struct
import subprocess
import threading
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

_clients = set()
_clients_lock = threading.Lock()


def broadcast(text: str):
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
        from mock_slam import MockSlam
        self.arm = MockArm(broadcast)
        self.dog = MockDog(broadcast)
        self.slam = MockSlam(broadcast)

    def send(self, cmd: dict):
        # 机器狗: {"type":"dog","cmd":"Move","args":{...}}
        # 建图导航: {"type":"slam","api_id":1102,"data":{...}}
        # 机械臂: 官方 JSON（含 address/funcode）或 {"type":"arm",...}
        if cmd.get("type") == "dog":
            self.dog.handle(cmd)
        elif cmd.get("type") == "slam":
            self.slam.handle(cmd)
        elif "address" in cmd and "funcode" in cmd:
            self.arm.handle_command(cmd)
        elif cmd.get("type") == "arm":
            self.arm.handle_command({k: v for k, v in cmd.items() if k != "type"})
        else:
            broadcast(json.dumps({"type": "sys", "event": "error",
                                  "message": "无法识别的报文"}))

    def close(self):
        pass


class RealBridge:
    """通过 dds_bridge 子进程与真实机械臂通信（stdin 发指令，stdout 收反馈）。"""

    name = "real"

    def __init__(self, nic: str | None):
        exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "dds_bridge")
        cmd = [exe] + ([nic] if nic else [])
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        for line in self.proc.stdout:
            line = line.strip()
            if line:
                broadcast(line)

    def send(self, cmd: dict):
        self.proc.stdin.write(json.dumps(cmd, separators=(",", ":")) + "\n")
        self.proc.stdin.flush()

    def close(self):
        self.proc.terminate()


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
        if self.path == "/api/mode":
            self._json({"mode": self.server.bridge.name})
            return
        super().do_GET()

    def _json(self, obj):
        body = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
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
                self.server.bridge.send(cmd)
        except (ConnectionError, OSError):
            pass
        finally:
            conn.close()
            with _clients_lock:
                _clients.discard(conn)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", metavar="NIC", nargs="?", const="", default=None,
                    help="连接真实机械臂，可指定网卡名，如 --real eth0")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    if args.real is not None:
        bridge = RealBridge(args.real or None)
        print(f"[server] 真实模式，dds_bridge 网卡: {args.real or '默认'}")
    else:
        bridge = MockBridge()
        print("[server] Mock 模式（模拟机械臂）")

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.bridge = bridge
    server.daemon_threads = True
    print(f"[server] 打开浏览器访问  http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
