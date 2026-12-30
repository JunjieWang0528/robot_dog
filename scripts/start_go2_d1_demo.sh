#!/usr/bin/env bash
# One-command Go2 + D1-550 pick-and-place simulation.
# Existing D1-only sim remains: /home/wangjunjie/桌面/D1_SDK/start_sim.sh
set -euo pipefail

WS="${D1_WS:-/home/wangjunjie/d1_ws}"
GUI="${GUI:-true}"
RVIZ="${RVIZ:-false}"
LOG="${GO2_D1_LOG:-/tmp/go2_d1_demo.log}"

export DISPLAY="${DISPLAY:-:0}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble not found" >&2
  exit 1
fi

need_go2() {
  local root="$1"
  [[ -f "$root/urdf/go2_description.urdf" ]] || return 1
  [[ -f "$root/dae/base.dae" ]] || return 1
  [[ -f "$root/dae/hip.dae" ]] || return 1
  [[ -f "$root/dae/thigh.dae" ]] || return 1
  [[ -f "$root/dae/calf.dae" ]] || return 1
  [[ -f "$root/dae/foot.dae" ]] || return 1
  grep -q "FL_hip_joint" "$root/urdf/go2_description.urdf" || return 1
  grep -q "RR_calf_joint" "$root/urdf/go2_description.urdf" || return 1
}

if ! need_go2 "$WS/src/go2_description"; then
  echo "Official Go2 model is incomplete in $WS/src/go2_description" >&2
  echo "Need URDF + dae meshes and 12 leg joints." >&2
  exit 1
fi

# Gazebo Classic cannot share a master with the leftover D1-only gzserver.
if pgrep -x gzserver >/dev/null 2>&1; then
  echo "[go2_d1] Stopping existing gzserver so the combined demo can start."
  echo "[go2_d1] D1-only sim is unchanged; restart it later with start_sim.sh"
  pkill -f "d1_550_description sim.launch.py" 2>/dev/null || true
  pkill -x gzserver 2>/dev/null || true
  pkill -x gzclient 2>/dev/null || true
  sleep 2
fi

# ROS/colcon setup scripts read unset variables.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

echo "[go2_d1] Building workspace packages"
cd "$WS"
colcon build --packages-select go2_description d1_550_description go2_d1_bringup --symlink-install

# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

GO2_SHARE="$(ros2 pkg prefix go2_description)/share/go2_description"
D1_SHARE="$(ros2 pkg prefix d1_550_description)/share/d1_550_description"
BRINGUP_SHARE="$(ros2 pkg prefix go2_d1_bringup)/share/go2_d1_bringup"
URDF_OUT="$WS/src/go2_d1_bringup/urdf/go2_d1.urdf"
# Keep install tree in sync when using --symlink-install; also write install copy.
python3 "$WS/src/go2_d1_bringup/scripts/build_combined_urdf.py" \
  --go2-urdf "$GO2_SHARE/urdf/go2_description.urdf" \
  --d1-urdf "$D1_SHARE/urdf/d1_550_description.urdf" \
  --output "$URDF_OUT"
mkdir -p "$BRINGUP_SHARE/urdf"
if [[ "$(readlink -f "$URDF_OUT")" != "$(readlink -f "$BRINGUP_SHARE/urdf/go2_d1.urdf")" ]]; then
  cp -f "$URDF_OUT" "$BRINGUP_SHARE/urdf/go2_d1.urdf"
fi

SPAWN_Z="$(python3 - <<PY
import os, sys
sys.path.insert(0, "$WS/src/go2_d1_bringup/scripts")
from kinematics import UrdfKinematics
xml=open("$URDF_OUT", encoding="utf-8").read()
kin=UrdfKinematics(xml)
stand={
 "FL_hip_joint":0.0,"FL_thigh_joint":0.80,"FL_calf_joint":-1.60,
 "FR_hip_joint":0.0,"FR_thigh_joint":0.80,"FR_calf_joint":-1.60,
 "RL_hip_joint":0.0,"RL_thigh_joint":0.80,"RL_calf_joint":-1.60,
 "RR_hip_joint":0.0,"RR_thigh_joint":0.80,"RR_calf_joint":-1.60,
}
zs=[kin.fk("base", f, stand)[2,3] for f in ("FL_foot","FR_foot","RL_foot","RR_foot")]
print(f"{-min(zs)+0.012:.4f}")
PY
)"
echo "[go2_d1] spawn_z=$SPAWN_Z"

export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:$(ros2 pkg prefix go2_description)/share:$(ros2 pkg prefix d1_550_description)/share:$(ros2 pkg prefix go2_d1_bringup)/share:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$(ros2 pkg prefix go2_d1_bringup)/lib:${GAZEBO_PLUGIN_PATH:-}"

cleanup() {
  if [[ -n "${DEMO_PID:-}" ]]; then kill "$DEMO_PID" 2>/dev/null || true; fi
  if [[ -n "${LAUNCH_PID:-}" ]]; then kill "$LAUNCH_PID" 2>/dev/null || true; fi
  pkill -x gzserver 2>/dev/null || true
  pkill -x gzclient 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[go2_d1] Launching Gazebo (gui=$GUI rviz=$RVIZ). DISPLAY=$DISPLAY"
ros2 launch go2_d1_bringup demo.launch.py gui:="$GUI" rviz:="$RVIZ" spawn_z:="$SPAWN_Z" &
LAUNCH_PID=$!

echo "[go2_d1] Waiting for combined model, joints, and camera"
for i in $(seq 1 60); do
  if python3 - <<'PY'
import sys
import rclpy
from sensor_msgs.msg import JointState
rclpy.init()
node = rclpy.create_node("wait_joint_states")
got = {"ok": False}
node.create_subscription(JointState, "/joint_states", lambda _msg: got.__setitem__("ok", True), 10)
rclpy.spin_once(node, timeout_sec=1.5)
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if got["ok"] else 1)
PY
  then
    echo "[go2_d1] joint_states ready"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "[go2_d1] launch exited early" >&2
    exit 1
  fi
  sleep 1
  if [[ "$i" -eq 60 ]]; then
    echo "[go2_d1] timeout waiting for /joint_states" >&2
    exit 1
  fi
done

echo "[go2_d1] Running automatic sequence. GUI=$GUI  view with GUI=true if needed."
rm -f "$LOG"
set +e
python3 "$WS/src/go2_d1_bringup/scripts/demo_sequence.py" &
DEMO_PID=$!
# The sequence node keeps holding the final pose; wait on Gazebo/launch.
while kill -0 "$LAUNCH_PID" 2>/dev/null; do
  if ! kill -0 "$DEMO_PID" 2>/dev/null; then
    wait "$DEMO_PID"
    DEMO_RC=$?
    echo "[go2_d1] Sequence exit code: $DEMO_RC"
    echo "[go2_d1] Log: $LOG"
    if [[ "$DEMO_RC" -ne 0 ]]; then
      echo "[go2_d1] Demo did not finish successfully. See $LOG" >&2
    fi
    echo "[go2_d1] Gazebo stays open so the scene can be watched. Ctrl+C to stop."
    wait "$LAUNCH_PID"
    break
  fi
  if grep -q "DEMO SUCCESS" "$LOG" 2>/dev/null; then
    echo "[go2_d1] Sequence complete. Holding pose. Ctrl+C to stop."
    echo "[go2_d1] Log: $LOG"
    wait "$LAUNCH_PID"
    break
  fi
  sleep 1
done
wait "$DEMO_PID" 2>/dev/null || true
