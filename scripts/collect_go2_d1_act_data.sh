#!/usr/bin/env bash
# Collect successful Go2+D1 ACT episodes: scene/front cameras + arm qpos/action.
# Does not train YOLO or ACT.
set -euo pipefail

WS="${D1_WS:-/home/wangjunjie/d1_ws}"
DATA_ROOT="${GO2_D1_ACT_DATA:-/home/wangjunjie/go2_d1_act_data}"
EPISODE_DIR="$DATA_ROOT/episodes"
TARGET="${ACT_TARGET_EPISODES:-20}"
MIN_TARGET="${ACT_MIN_EPISODES:-10}"
MAX_ATTEMPTS="${ACT_MAX_ATTEMPTS:-40}"
SEED_BASE="${ACT_SEED_BASE:-41000}"
GUI=false
RVIZ=false

export DISPLAY="${DISPLAY:-:0}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
export PYTHONPATH="/home/wangjunjie/.local/opt/h5py/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="/home/wangjunjie/.local/opt/h5py/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble not found" >&2
  exit 1
fi

stop_sim() {
  pkill -f "go2_d1_bringup demo.launch.py" 2>/dev/null || true
  pkill -f "demo_sequence.py" 2>/dev/null || true
  pkill -x gzserver 2>/dev/null || true
  pkill -x gzclient 2>/dev/null || true
  sleep 2
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x gzclient 2>/dev/null || true
}

if pgrep -x gzserver >/dev/null 2>&1 || pgrep -f "demo_sequence.py" >/dev/null 2>&1; then
  echo "[act] Stopping the existing Gazebo/demo so collection can run headless."
  stop_sim
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
echo "[act] Building workspace packages"
cd "$WS"
colcon build --packages-select go2_description d1_550_description go2_d1_bringup --symlink-install
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

GO2_SHARE="$(ros2 pkg prefix go2_description)/share/go2_description"
D1_SHARE="$(ros2 pkg prefix d1_550_description)/share/d1_550_description"
BRINGUP_SHARE="$(ros2 pkg prefix go2_d1_bringup)/share/go2_d1_bringup"
URDF_OUT="$WS/src/go2_d1_bringup/urdf/go2_d1.urdf"
python3 "$WS/src/go2_d1_bringup/scripts/build_combined_urdf.py" \
  --go2-urdf "$GO2_SHARE/urdf/go2_description.urdf" \
  --d1-urdf "$D1_SHARE/urdf/d1_550_description.urdf" \
  --output "$URDF_OUT"
mkdir -p "$BRINGUP_SHARE/urdf"
if [[ "$(readlink -f "$URDF_OUT")" != "$(readlink -f "$BRINGUP_SHARE/urdf/go2_d1.urdf")" ]]; then
  cp -f "$URDF_OUT" "$BRINGUP_SHARE/urdf/go2_d1.urdf"
fi

SPAWN_Z="$(python3 - <<PY
import sys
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

export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:$(ros2 pkg prefix go2_description)/share:$(ros2 pkg prefix d1_550_description)/share:$(ros2 pkg prefix go2_d1_bringup)/share:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$(ros2 pkg prefix go2_d1_bringup)/lib:${GAZEBO_PLUGIN_PATH:-}"

mkdir -p "$EPISODE_DIR" "$DATA_ROOT/preview" "$DATA_ROOT/logs"
LOG_INDEX="$DATA_ROOT/collection_log.txt"
echo "[act] Collection start $(date -Iseconds) target=$TARGET min=$MIN_TARGET" | tee -a "$LOG_INDEX"

successes=0
failures=0
attempt=0
# Continue numbering after any existing successful files.
existing=$(find "$EPISODE_DIR" -maxdepth 1 -name 'episode_*.hdf5' | wc -l)
successes=$existing

cleanup_all() {
  stop_sim
}
trap cleanup_all EXIT INT TERM

wait_for_joints() {
  local i
  for i in $(seq 1 70); do
    if python3 - <<'PY'
import sys
import rclpy
from sensor_msgs.msg import JointState
rclpy.init()
node = rclpy.create_node("wait_joint_states_act")
got = {"ok": False}
node.create_subscription(JointState, "/joint_states", lambda _msg: got.__setitem__("ok", True), 10)
rclpy.spin_once(node, timeout_sec=1.5)
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if got["ok"] else 1)
PY
    then
      return 0
    fi
    sleep 1
  done
  return 1
}

while [[ "$successes" -lt "$TARGET" && "$attempt" -lt "$MAX_ATTEMPTS" ]]; do
  attempt=$((attempt + 1))
  seed=$((SEED_BASE + successes * 100 + attempt))
  ep_index=$(printf "%03d" "$successes")
  ep_path="$EPISODE_DIR/episode_${ep_index}.hdf5"
  tmp_path="/tmp/go2_d1_act_episode.hdf5"
  demo_log="$DATA_ROOT/logs/attempt_${attempt}_seed_${seed}.log"
  rm -f "$tmp_path" "${tmp_path%.hdf5}.json"
  echo "[act] Attempt $attempt/$MAX_ATTEMPTS seed=$seed -> episode_${ep_index}" | tee -a "$LOG_INDEX"

  stop_sim
  ros2 launch go2_d1_bringup demo.launch.py gui:="$GUI" rviz:="$RVIZ" spawn_z:="$SPAWN_Z" spawn_x:=0.20 spawn_y:=0.0 \
    >"$DATA_ROOT/logs/gazebo_attempt_${attempt}.log" 2>&1 &
  launch_pid=$!

  if ! wait_for_joints; then
    echo "[act] FAIL attempt $attempt: /joint_states timeout" | tee -a "$LOG_INDEX"
    failures=$((failures + 1))
    kill "$launch_pid" 2>/dev/null || true
    stop_sim
    continue
  fi

  set +e
  CUBE_SEED="$seed" \
  GO2_D1_RECORD=1 \
  GO2_D1_SKIP_APPROACH=1 \
  GO2_D1_EXIT_ON_DONE=1 \
  GO2_D1_EPISODE_PATH="$tmp_path" \
  GO2_D1_LOG="$demo_log" \
  GO2_D1_IMAGE_DIR="/tmp/go2_d1_fixed_camera_act" \
    timeout 180 python3 "$WS/src/go2_d1_bringup/scripts/demo_sequence.py"
  demo_rc=$?
  set -e

  kill "$launch_pid" 2>/dev/null || true
  stop_sim

  if [[ "$demo_rc" -eq 0 && -f "$tmp_path" ]] && grep -q "DEMO SUCCESS" "$demo_log"; then
    mv -f "$tmp_path" "$ep_path"
    if [[ -f /tmp/go2_d1_act_episode.json ]]; then
      mv -f /tmp/go2_d1_act_episode.json "$EPISODE_DIR/episode_${ep_index}.json"
    fi
    successes=$((successes + 1))
    echo "[act] SUCCESS saved $ep_path" | tee -a "$LOG_INDEX"
  else
    failures=$((failures + 1))
    rm -f "$tmp_path" /tmp/go2_d1_act_episode.json
    echo "[act] FAIL attempt $attempt rc=$demo_rc seed=$seed; discarded" | tee -a "$LOG_INDEX"
    if [[ -f "$demo_log" ]]; then
      tail -n 8 "$demo_log" | tee -a "$LOG_INDEX" || true
    fi
  fi

  avail_kb=$(awk '/MemAvailable/ {print $2}' /proc/meminfo)
  if [[ "$successes" -ge "$MIN_TARGET" && "$avail_kb" -lt 700000 ]]; then
    echo "[act] Stopping at $successes successes because available RAM is low (${avail_kb} kB)." | tee -a "$LOG_INDEX"
    break
  fi
done

echo "[act] Finished successes=$successes failures=$failures attempts=$attempt" | tee -a "$LOG_INDEX"
if [[ "$successes" -lt "$MIN_TARGET" ]]; then
  echo "[act] Dataset is incomplete: fewer than $MIN_TARGET successful episodes." | tee -a "$LOG_INDEX"
  exit 2
fi
exit 0
