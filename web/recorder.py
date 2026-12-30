"""同步录制：相机画面 + 关节反馈 + 网页动作。

每次成功保存一个回合目录：
  recordings/episode_YYYYMMDD_HHMMSS/
    meta.json
    samples.jsonl
    frames/000000.jpg
"""
from __future__ import annotations

import io
import json
import os
import struct
import subprocess
import sys
import threading
import time
from datetime import datetime

NUM_JOINTS = 7
JOINT_NAMES = ["J0", "J1", "J2", "J3", "J4", "J5", "gripper_mm"]
SAMPLE_HZ = 10.0
SAMPLE_PERIOD = 1.0 / SAMPLE_HZ
JPEG_MAGIC = b"JPG1"


def _now() -> float:
    return time.time()


def _jpeg_from_rgb(width: int, height: int, rgb: bytes, quality: int = 80) -> bytes:
    from PIL import Image
    image = Image.frombytes("RGB", (width, height), rgb)
    buf = io.BytesIO()
    image.save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


class CameraSource:
    name = "none"

    def start(self):
        pass

    def close(self):
        pass

    def latest(self):
        """Return (jpeg_bytes or None, timestamp, source_name)."""
        return None, 0.0, self.name

    def status(self) -> dict:
        jpeg, ts, source = self.latest()
        return {
            "source": source,
            "ready": jpeg is not None,
            "age_s": None if jpeg is None else max(0.0, _now() - ts),
        }


class MockCamera(CameraSource):
    """无真机时生成带关节示意的预览图，便于先跑通录制流程。"""

    name = "mock"

    def __init__(self, state_fn):
        self._state_fn = state_fn
        self._lock = threading.Lock()
        self._jpeg = None
        self._ts = 0.0
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None

    def latest(self):
        with self._lock:
            return self._jpeg, self._ts, self.name

    def _loop(self):
        from PIL import Image, ImageDraw
        while not self._stop.is_set():
            qpos, action = self._state_fn()
            img = Image.new("RGB", (640, 360), (18, 24, 34))
            draw = ImageDraw.Draw(img)
            draw.ellipse((70, 20, 570, 340), outline=(46, 196, 182), width=3)
            # 用 J0 驱动方块水平位置，夹爪开度驱动方块大小，方便核对录制是否跟上动作。
            j0 = float(qpos[0]) if qpos else 0.0
            grip = float(qpos[6]) if qpos and len(qpos) > 6 else 30.0
            cx = int(320 + max(-120, min(120, j0)))
            size = int(18 + max(0.0, min(65.0, grip)) * 0.35)
            draw.rectangle((cx - size, 210 - size, cx + size, 210 + size), fill=(196, 48, 48))
            draw.rectangle((40, 300, 600, 328), fill=(12, 16, 24))
            text = "MOCK  " + " ".join(f"{v:.0f}" for v in (qpos or [0] * 7))
            draw.text((48, 306), text, fill=(220, 230, 240))
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=80)
            jpeg = buf.getvalue()
            with self._lock:
                self._jpeg = jpeg
                self._ts = _now()
            self._stop.wait(SAMPLE_PERIOD)


class PlaceholderCamera(CameraSource):
    def __init__(self, label: str, source_name: str):
        self.name = source_name
        self._label = label
        self._jpeg = None
        self._ts = 0.0

    def start(self):
        from PIL import Image, ImageDraw
        img = Image.new("RGB", (640, 360), (28, 18, 18))
        draw = ImageDraw.Draw(img)
        draw.text((36, 160), self._label, fill=(240, 200, 200))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=80)
        self._jpeg = buf.getvalue()
        self._ts = _now()

    def latest(self):
        return self._jpeg, self._ts, self.name


class SimCamera(CameraSource):
    name = "sim_front"

    TOPICS = (
        "/go2_d1/front_camera/image_raw",
        "/go2/front_camera/image_raw",
        "/go2_d1/scene_camera/image_raw",
    )

    def __init__(self):
        self._lock = threading.Lock()
        self._jpeg = None
        self._ts = 0.0
        self._topic = ""
        self._node = None
        self._executor = None
        self._fallback = PlaceholderCamera("SIM CAMERA WAITING", "sim_placeholder")

    def start(self):
        self._fallback.start()
        self._ensure_ros_paths()
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from sensor_msgs.msg import Image
        except ImportError:
            self.name = "sim_placeholder"
            return

        if not rclpy.ok():
            rclpy.init(args=None)
        node = Node("d1_web_record_camera")
        for topic in self.TOPICS:
            node.create_subscription(Image, topic, self._make_cb(topic), 5)
        self._node = node
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        threading.Thread(target=self._executor.spin, daemon=True).start()

    def close(self):
        try:
            if self._executor is not None:
                self._executor.shutdown()
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            pass
        self._executor = None
        self._node = None
        self._fallback.close()

    def latest(self):
        with self._lock:
            if self._jpeg is not None:
                return self._jpeg, self._ts, "sim:" + (self._topic or "front")
        return self._fallback.latest()

    def _make_cb(self, topic):
        def _cb(msg):
            jpeg = self._image_to_jpeg(msg)
            if not jpeg:
                return
            with self._lock:
                self._jpeg = jpeg
                self._ts = _now()
                self._topic = topic
        return _cb

    @staticmethod
    def _image_to_jpeg(msg) -> bytes | None:
        encoding = (msg.encoding or "").lower()
        width, height = int(msg.width), int(msg.height)
        data = bytes(msg.data)
        try:
            if encoding in ("rgb8", "bgr8"):
                if encoding == "bgr8":
                    rgb = bytearray(len(data))
                    rgb[0::3] = data[2::3]
                    rgb[1::3] = data[1::3]
                    rgb[2::3] = data[0::3]
                    data = bytes(rgb)
                return _jpeg_from_rgb(width, height, data)
            if encoding in ("mono8", "8uc1"):
                from PIL import Image
                image = Image.frombytes("L", (width, height), data).convert("RGB")
                buf = io.BytesIO()
                image.save(buf, format="JPEG", quality=80)
                return buf.getvalue()
        except Exception:
            return None
        return None

    @staticmethod
    def _ensure_ros_paths():
        pyver = f"python{sys.version_info.major}.{sys.version_info.minor}"
        extras = [
            f"/opt/ros/humble/lib/{pyver}/site-packages",
            "/opt/ros/humble/local/lib/python3.10/dist-packages",
        ]
        for path in extras:
            if os.path.isdir(path) and path not in sys.path:
                sys.path.append(path)
        lib_dirs = ["/opt/ros/humble/lib", "/opt/ros/humble/lib/x86_64-linux-gnu"]
        current = os.environ.get("LD_LIBRARY_PATH", "")
        parts = [p for p in current.split(":") if p]
        for path in lib_dirs:
            if os.path.isdir(path) and path not in parts:
                parts.insert(0, path)
        os.environ["LD_LIBRARY_PATH"] = ":".join(parts)


class RealCamera(CameraSource):
    name = "go2_front"

    def __init__(self, nic: str = ""):
        self.nic = (nic or "").strip()
        self._lock = threading.Lock()
        self._jpeg = None
        self._ts = 0.0
        self._error = ""
        self._proc = None
        self._stop = threading.Event()
        self._thread = None
        self._fallback = PlaceholderCamera("GO2 CAMERA WAITING", "go2_placeholder")

    def start(self):
        self._fallback.start()
        exe = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "build", "go2_camera_bridge"))
        if not os.path.isfile(exe) or not os.access(exe, os.X_OK):
            self._error = "未找到 go2_camera_bridge，请先编译 D1_SDK/build"
            return
        cmd = [exe] + ([self.nic] if self.nic else [])
        try:
            self._proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        except OSError as exc:
            self._error = f"相机桥启动失败：{exc}"
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        threading.Thread(target=self._err_reader, daemon=True).start()

    def close(self):
        self._stop.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=1.2)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._fallback.close()

    def latest(self):
        with self._lock:
            if self._jpeg is not None:
                return self._jpeg, self._ts, self.name
        return self._fallback.latest()

    def status(self) -> dict:
        info = super().status()
        info["error"] = self._error
        info["nic"] = self.nic
        return info

    def _err_reader(self):
        proc = self._proc
        if proc is None or proc.stderr is None:
            return
        try:
            for line in proc.stderr:
                text = line.decode("utf-8", "replace").strip()
                if text:
                    self._error = text[-200:]
        except Exception:
            pass

    def _reader(self):
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        buf = b""
        try:
            while not self._stop.is_set():
                chunk = proc.stdout.read(4096)
                if not chunk:
                    break
                buf += chunk
                while True:
                    idx = buf.find(JPEG_MAGIC)
                    if idx < 0:
                        buf = buf[-3:]
                        break
                    if idx > 0:
                        buf = buf[idx:]
                    if len(buf) < 8:
                        break
                    size = struct.unpack(">I", buf[4:8])[0]
                    if size <= 0 or size > 8_000_000:
                        buf = buf[4:]
                        continue
                    if len(buf) < 8 + size:
                        break
                    jpeg = buf[8:8 + size]
                    buf = buf[8 + size:]
                    if jpeg[:2] == b"\xff\xd8":
                        with self._lock:
                            self._jpeg = jpeg
                            self._ts = _now()
                            self._error = ""
        except Exception as exc:
            self._error = str(exc)


class EpisodeRecorder:
    def __init__(self, root_dir: str):
        self.root_dir = root_dir
        os.makedirs(self.root_dir, exist_ok=True)
        self._lock = threading.Lock()
        self.mode = "mock"
        self.nic = ""
        self.camera = MockCamera(self._snapshot_motion)
        self.qpos = [0.0] * NUM_JOINTS
        self.qvel = [0.0] * NUM_JOINTS
        self.action = [0.0] * NUM_JOINTS
        self._prev_qpos = [0.0] * NUM_JOINTS
        self._last_qpos_t = 0.0
        self.power = 0
        self.enable = 0
        self._have_qpos = False
        self._recording = False
        self._episode_dir = ""
        self._samples_fp = None
        self._index = 0
        self._started_at = 0.0
        self._camera_hits = 0
        self._stop = threading.Event()
        self._thread = None
        self.last_saved = ""
        self.message = "就绪"

    def start_sources(self, mode: str, nic: str = ""):
        self.close_sources()
        self.mode = mode
        self.nic = nic or ""
        if mode == "real":
            self.camera = RealCamera(self.nic)
        elif mode == "sim":
            self.camera = SimCamera()
        else:
            self.camera = MockCamera(self._snapshot_motion)
        self.camera.start()

    def close_sources(self):
        try:
            self.camera.close()
        except Exception:
            pass

    def close(self):
        if self._recording:
            self.stop(keep=False, success=False)
        self.close_sources()

    def on_command(self, cmd: dict):
        if not isinstance(cmd, dict):
            return
        if cmd.get("type") in ("dog", "slam"):
            return
        funcode = cmd.get("funcode")
        data = cmd.get("data") or {}
        with self._lock:
            if funcode == 1:
                try:
                    jid = int(data.get("id", -1))
                    if 0 <= jid < NUM_JOINTS:
                        self.action[jid] = float(data.get("angle", self.action[jid]))
                except (TypeError, ValueError):
                    pass
            elif funcode == 2:
                for i in range(NUM_JOINTS):
                    key = f"angle{i}"
                    if key in data:
                        try:
                            self.action[i] = float(data[key])
                        except (TypeError, ValueError):
                            pass
            elif funcode == 7:
                self.action = [0.0] * NUM_JOINTS

    def on_feedback_text(self, text: str):
        try:
            msg = json.loads(text)
        except json.JSONDecodeError:
            return
        self.on_feedback(msg)

    def on_feedback(self, msg: dict):
        if not isinstance(msg, dict) or msg.get("address") != 2:
            return
        data = msg.get("data") or {}
        with self._lock:
            if msg.get("funcode") == 1:
                updated = False
                for i in range(NUM_JOINTS):
                    key = f"angle{i}"
                    if key in data:
                        try:
                            self.qpos[i] = float(data[key])
                            updated = True
                        except (TypeError, ValueError):
                            pass
                if updated:
                    now = _now()
                    if self._last_qpos_t > 0.0:
                        dt = now - self._last_qpos_t
                        if dt > 1e-6:
                            self.qvel = [
                                (self.qpos[i] - self._prev_qpos[i]) / dt
                                for i in range(NUM_JOINTS)
                            ]
                    self._prev_qpos = list(self.qpos)
                    self._last_qpos_t = now
                    self._have_qpos = True
                    # 卸力拖动时没有目标指令，动作用当前关节角作为示教动作。
                    if not self.enable:
                        self.action = list(self.qpos)
            elif msg.get("funcode") == 3:
                self.power = int(data.get("power_status") or 0)
                self.enable = int(data.get("enable_status") or 0)

    def start(self) -> dict:
        with self._lock:
            if self._recording:
                return self.status_unlocked()
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            episode_dir = os.path.join(self.root_dir, f"episode_{stamp}")
            suffix = 1
            while os.path.exists(episode_dir):
                episode_dir = os.path.join(self.root_dir, f"episode_{stamp}_{suffix:02d}")
                suffix += 1
            os.makedirs(os.path.join(episode_dir, "frames"), exist_ok=False)
            self._episode_dir = episode_dir
            self._samples_fp = open(os.path.join(episode_dir, "samples.jsonl"), "w", encoding="utf-8")
            self._index = 0
            self._camera_hits = 0
            self._started_at = _now()
            self._recording = True
            self.message = "正在录制"
            if not self._have_qpos:
                self.action = list(self.qpos)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self.status()

    def stop(self, keep: bool = True, success: bool = True) -> dict:
        thread = None
        with self._lock:
            if not self._recording:
                return self.status_unlocked()
            self._recording = False
            thread = self._thread
            self._thread = None
        self._stop.set()
        if thread:
            thread.join(timeout=2.0)
        with self._lock:
            episode_dir = self._episode_dir
            samples = self._index
            camera_hits = self._camera_hits
            started = self._started_at
            if self._samples_fp:
                try:
                    self._samples_fp.close()
                except OSError:
                    pass
                self._samples_fp = None
            self._episode_dir = ""
            if not keep:
                self._remove_episode(episode_dir)
                self.message = "已丢弃本次录制"
                self.last_saved = ""
                return self.status_unlocked()
            meta = {
                "success": bool(success),
                "mode": self.mode,
                "nic": self.nic,
                "camera": self.camera.status().get("source"),
                "fps_nominal": SAMPLE_HZ,
                "joint_names": JOINT_NAMES,
                "qpos_unit": "J0-J5 为度，夹爪为毫米",
                "qvel_unit": "J0-J5 为度/秒，夹爪为毫米/秒，由相邻 qpos 差分得到",
                "started_at": started,
                "stopped_at": _now(),
                "num_samples": samples,
                "camera_frames": camera_hits,
                "note": "observations.image 对应 frames 中的 JPEG；action 为网页目标角，卸力拖动时等于当前关节角。",
            }
            with open(os.path.join(episode_dir, "meta.json"), "w", encoding="utf-8") as fp:
                json.dump(meta, fp, ensure_ascii=False, indent=2)
            self.last_saved = episode_dir
            self.message = f"已保存 {samples} 帧"
            return self.status_unlocked()

    def status(self) -> dict:
        with self._lock:
            return self.status_unlocked()

    def preview_jpeg(self):
        jpeg, _ts, _source = self.camera.latest()
        return jpeg

    def list_episodes(self, limit: int = 12) -> list:
        items = []
        try:
            names = sorted(os.listdir(self.root_dir), reverse=True)
        except OSError:
            return items
        for name in names:
            path = os.path.join(self.root_dir, name)
            meta_path = os.path.join(path, "meta.json")
            if not os.path.isdir(path) or not os.path.isfile(meta_path):
                continue
            try:
                with open(meta_path, encoding="utf-8") as fp:
                    meta = json.load(fp)
            except (OSError, json.JSONDecodeError):
                meta = {}
            items.append({
                "name": name,
                "path": path,
                "success": meta.get("success"),
                "num_samples": meta.get("num_samples"),
                "camera": meta.get("camera"),
            })
            if len(items) >= limit:
                break
        return items

    def status_unlocked(self) -> dict:
        cam = self.camera.status()
        elapsed = (_now() - self._started_at) if self._recording else 0.0
        return {
            "ok": True,
            "recording": self._recording,
            "mode": self.mode,
            "message": self.message,
            "episode_dir": self._episode_dir,
            "samples": self._index,
            "elapsed_s": round(elapsed, 2),
            "last_saved": self.last_saved,
            "have_qpos": self._have_qpos,
            "camera": cam,
            "episodes": self.list_episodes(),
        }

    def _snapshot_motion(self):
        with self._lock:
            return list(self.qpos), list(self.action)

    def _loop(self):
        next_t = _now()
        while not self._stop.is_set():
            self._write_sample()
            next_t += SAMPLE_PERIOD
            delay = next_t - _now()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = _now()

    def _write_sample(self):
        jpeg, cam_ts, source = self.camera.latest()
        with self._lock:
            if not self._recording or self._samples_fp is None:
                return
            index = self._index
            qpos = [round(v, 3) for v in self.qpos]
            qvel = [round(v, 3) for v in self.qvel]
            action = [round(v, 3) for v in self.action]
            episode_dir = self._episode_dir
            power = self.power
            enable = self.enable
        image_rel = ""
        camera_ok = False
        if jpeg:
            image_rel = f"frames/{index:06d}.jpg"
            path = os.path.join(episode_dir, image_rel)
            try:
                with open(path, "wb") as fp:
                    fp.write(jpeg)
                camera_ok = not str(source).endswith("placeholder")
            except OSError:
                image_rel = ""
                camera_ok = False
        sample = {
            "t": _now(),
            "camera_t": cam_ts,
            "camera": source,
            "camera_ok": camera_ok,
            "image": image_rel,
            "qpos": qpos,
            "qvel": qvel,
            "action": action,
            "power": power,
            "enable": enable,
        }
        with self._lock:
            if not self._recording or self._samples_fp is None:
                return
            self._samples_fp.write(json.dumps(sample, ensure_ascii=False) + "\n")
            self._samples_fp.flush()
            self._index += 1
            if camera_ok:
                self._camera_hits += 1

    @staticmethod
    def _remove_episode(path: str):
        if not path or not os.path.isdir(path):
            return
        for root, dirs, files in os.walk(path, topdown=False):
            for name in files:
                try:
                    os.remove(os.path.join(root, name))
                except OSError:
                    pass
            for name in dirs:
                try:
                    os.rmdir(os.path.join(root, name))
                except OSError:
                    pass
        try:
            os.rmdir(path)
        except OSError:
            pass
