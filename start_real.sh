#!/usr/bin/env bash
# 实机控制：网页经 dds_bridge 连接真实 D1-550
# Real-arm control: web UI talks to the physical D1-550 through dds_bridge
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
NIC="${1:-}"
PORT="${PORT:-8080}"

if [[ ! -x "$ROOT/build/dds_bridge" ]]; then
  echo "未找到 $ROOT/build/dds_bridge，请先在 D1_SDK/build 中编译" >&2
  exit 1
fi
if [[ ! -x "$ROOT/build/go2_camera_bridge" ]]; then
  echo "未找到 $ROOT/build/go2_camera_bridge，网页仍可控制机械臂，但无法读取 Go2 相机。" >&2
fi

echo "[start_real] 真实模式  http://localhost:${PORT}  网卡: ${NIC:-默认}"
cd "$ROOT/web"
if [[ -n "$NIC" ]]; then
  exec python3 server.py --real "$NIC" --port "$PORT"
else
  exec python3 server.py --real --port "$PORT"
fi
