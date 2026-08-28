#!/usr/bin/env bash


set -euo pipefail

R1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
GHAND_IO_ROOT="${R1_ROOT}/external/ghand-io"
GATEWAY="${GHAND_IO_ROOT}/scripts/run_gateway.sh"
GATEWAY_PORT="${GATEWAY_PORT:-8080}"
STATUS_URL="http://127.0.0.1:${GATEWAY_PORT}/api/v1/status"
SELECT_URL="http://127.0.0.1:${GATEWAY_PORT}/api/v1/hands/select"

gateway_pid=""
bridge_pid=""
selection_watch_pid=""

stop_child() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 1 30); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -TERM "$pid" 2>/dev/null || true
}

cleanup() {
  trap - EXIT INT TERM
  stop_child "$bridge_pid"
  stop_child "$selection_watch_pid"
  stop_child "$gateway_pid"
  [[ -z "$bridge_pid" ]] || wait "$bridge_pid" 2>/dev/null || true
  [[ -z "$selection_watch_pid" ]] || wait "$selection_watch_pid" 2>/dev/null || true
  [[ -z "$gateway_pid" ]] || wait "$gateway_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM


stop_existing_gateway() {

  if command -v fuser >/dev/null 2>&1; then
    fuser -k "${GATEWAY_PORT}/tcp" >/dev/null 2>&1 || true
  fi

  if command -v pkill >/dev/null 2>&1; then
    pkill -f 'external/ghand-io/scripts/run_gateway.sh' 2>/dev/null || true
    pkill -f 'io_gateway.backend.main' 2>/dev/null || true
  fi

  for _ in $(seq 1 50); do
    curl -sf --max-time 1 "$STATUS_URL" >/dev/null 2>&1 || return 0
    sleep 0.1
  done
}
stop_existing_gateway

echo "[run_glove] 启动数据手套网关（Web 控制台会自动打开）..."

"$GATEWAY" &
gateway_pid=$!

ready=0
for _ in $(seq 1 100); do
  if curl -sf --max-time 1 "$STATUS_URL" >/dev/null 2>&1; then
    ready=1
    break
  fi
  if ! kill -0 "$gateway_pid" 2>/dev/null; then
    wait "$gateway_pid" || true
    echo "[run_glove] ERROR: ghand-io 网关启动失败。" >&2
    exit 3
  fi
  sleep 0.2
done
if [[ "$ready" -ne 1 ]]; then
  echo "[run_glove] ERROR: 网关 20 秒内未就绪：$STATUS_URL" >&2
  exit 4
fi


curl -sf --max-time 20 \
  -H "Content-Type: application/json" \
  -d '{"hands":["ghand5"]}' \
  "$SELECT_URL" >/dev/null || true
echo "[run_glove] 已选择 ghand5 映射。网页：http://127.0.0.1:${GATEWAY_PORT}/"


ghand5_pipeline_ready() {
  python3 -c '
import json, sys
try:
    status = json.loads(sys.argv[1])
except (IndexError, TypeError, ValueError, json.JSONDecodeError):
    raise SystemExit(1)
processes = status.get("processes") or {}
side = status.get("topology")
controller = f"controller_{side}@ghand5" if side in ("left", "right") else ""
ready = (
    "ghand5" in (status.get("hands") or [])
    and (status.get("sync_ready") or {}).get("ghand5") is True
    and (processes.get("transform@ghand5") or {}).get("running") is True
    and bool(controller)
    and (processes.get(controller) or {}).get("running") is True
)
raise SystemExit(0 if ready else 1)
' "$1"
}

glove_present() {
  python3 -c '
import json, sys
try:
    status = json.loads(sys.argv[1])
except (IndexError, TypeError, ValueError, json.JSONDecodeError):
    raise SystemExit(1)
devices = status.get("topology_devices") or {}
side = status.get("topology")
ready = side in ("left", "right") and bool(devices.get(side))
raise SystemExit(0 if ready else 1)
' "$1"
}

watch_ghand5_selection() {
  local status=""
  while kill -0 "$gateway_pid" 2>/dev/null; do
    status="$(curl -sf --max-time 2 "$STATUS_URL" 2>/dev/null || true)"
    if [[ -n "$status" ]] && ghand5_pipeline_ready "$status"; then
      sleep 2
      continue
    fi


    if [[ -n "$status" ]] && glove_present "$status"; then
      echo "[run_glove] 检测到手套已重连但 ghand5 映射未运行，正在自动恢复..."
      if curl -sf --max-time 20 \
          -H "Content-Type: application/json" \
          -d '{"hands":["ghand5"]}' \
          "$SELECT_URL" >/dev/null; then
        echo "[run_glove] ghand5 映射与关节话题已恢复。"
      else
        echo "[run_glove] 警告：ghand5 自动恢复失败，将继续重试。" >&2
      fi
    fi
    sleep 2
  done
}

if [[ -n "$gateway_pid" ]]; then
  watch_ghand5_selection &
  selection_watch_pid=$!
fi


if [ -f /opt/ros/humble/setup.bash ]; then


  set +eu

  source /opt/ros/humble/setup.bash
  set -eu
fi
echo "[run_glove] 启动手套桥（→ /tmp/r1_glove_state.json）..."
python3 "${R1_ROOT}/scripts/GHand-R1-real/glove_state_bridge.py" &
bridge_pid=$!

echo "[run_glove] 手套链路已启动。按 Ctrl+C 停止。"

set +e
wait -n "$bridge_pid" ${gateway_pid:+"$gateway_pid"}
status=$?
set -e
echo "[run_glove] 一个进程退出，正在关闭另一条链路。"
exit "$status"

