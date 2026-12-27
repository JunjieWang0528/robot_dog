#!/usr/bin/env bash
# 仿真控制：Gazebo 运动 + RViz 镜像 + 网页 :8080
# Simulation control: Gazebo motion, RViz mirror, web UI on :8080
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
WS="${D1_WS:-/home/wangjunjie/d1_ws}"
PORT="${PORT:-8080}"
GUI="${GUI:-true}"
RVIZ="${RVIZ:-true}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "未找到 ROS 2 Humble：/opt/ros/humble/setup.bash" >&2
  exit 1
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "未找到工作空间 $WS/install/setup.bash，请先 colcon build" >&2
  exit 1
fi

# VMware / 无独立显卡时用软件 GL，避免 Gazebo 黑屏
export DISPLAY="${DISPLAY:-:0}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"

# ROS setup.bash 会读取未定义变量，需临时关闭 nounset
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

# URDF package:// meshes become model://d1_550_description/... in Gazebo.
# gzclient must see this path, including when the GUI is opened later.
GAZEBO_PKG_SHARE="$WS/install/d1_550_description/share"
export GAZEBO_MODEL_PATH="${GAZEBO_PKG_SHARE}${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"

cleanup() {
  if [[ -n "${LAUNCH_PID:-}" ]]; then kill "$LAUNCH_PID" 2>/dev/null || true; fi
  if [[ -n "${SERVER_PID:-}" ]]; then kill "$SERVER_PID" 2>/dev/null || true; fi
}
trap cleanup EXIT INT TERM

echo "[start_sim] 启动 Gazebo 仿真 (gui=$GUI rviz=$RVIZ)"
ros2 launch d1_550_description sim.launch.py gui:="$GUI" rviz:="$RVIZ" &
LAUNCH_PID=$!

echo "[start_sim] 等待 /joint_states ..."
for i in $(seq 1 60); do
  if timeout 2 ros2 topic echo /joint_states --once >/dev/null 2>&1; then
    echo "[start_sim] 已收到关节状态"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[start_sim] 仿真进程已退出" >&2
    exit 1
  fi
  sleep 1
  if [[ "$i" -eq 60 ]]; then
    echo "[start_sim] 等待 /joint_states 超时。可改用 GUI=false 无头运行。" >&2
    exit 1
  fi
done

echo "[start_sim] 启动网页  http://localhost:${PORT}   模式: 仿真"
cd "$ROOT/web"
python3 server.py --sim --port "$PORT" &
SERVER_PID=$!
wait "$SERVER_PID"
