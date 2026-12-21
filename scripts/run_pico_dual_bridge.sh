#!/usr/bin/env bash
set -euo pipefail


SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PICO_ROOT="${PICO_ROOT:-/opt/apps/roboticsservice}"
CONSOLE_DEMO="$PICO_ROOT/ConsoleDemo"
PICO_SDK_LIB="$PICO_ROOT/SDK/x64"
PICO_SERVICE="$PICO_ROOT/RoboticsServiceProcess"
BRIDGE="${SCRIPT_DIR}/../src/pico/reader.py"
PICO_PC_IP="${PICO_PC_IP:?Set PICO_PC_IP to the PC Wi-Fi IPv4 address}"
PICO_SERVICE_PORT="${PICO_SERVICE_PORT:-63901}"

service_pid=""
service_owned=0

stop_service() {
    if [[ "$service_owned" -eq 1 && -n "$service_pid" ]] \
        && kill -0 "$service_pid" 2>/dev/null; then
        kill -TERM "$service_pid" 2>/dev/null || true
        wait "$service_pid" 2>/dev/null || true
    fi
}
trap stop_service EXIT
trap 'exit 130' INT
trap 'exit 143' TERM


if [[ ! -x "$CONSOLE_DEMO" ]]; then
    echo "[ERROR] ConsoleDemo not found: $CONSOLE_DEMO" >&2
    exit 1
fi
if [[ ! -x "$PICO_SERVICE" ]]; then
    echo "[ERROR] RoboticsServiceProcess not found: $PICO_SERVICE" >&2
    exit 1
fi
if [[ ! -f "$PICO_SDK_LIB/libPXREARobotSDK.so" ]]; then
    echo "[ERROR] libPXREARobotSDK.so not found: $PICO_SDK_LIB" >&2
    exit 1
fi
if [[ ! -f "$BRIDGE" ]]; then
    echo "[ERROR] src/pico/reader.py not found: $BRIDGE" >&2
    exit 1
fi

export LD_LIBRARY_PATH="$PICO_SDK_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"


if ! ip -4 -o address show | awk '{print $4}' \
    | cut -d/ -f1 | grep -Fxq "$PICO_PC_IP"; then
    echo "[ERROR] This machine does not have IP $PICO_PC_IP" >&2
    echo "[HINT] Set PICO_PC_IP=... to match your current WiFi IPv4" >&2
    ip -4 -br address show >&2 || true
    exit 2
fi


if service_pid="$(pgrep -o -f '[R]oboticsServiceProcess' || true)" \
    && [[ -n "$service_pid" ]]; then
    echo "[PICO Service] Already running pid=$service_pid"
else
    echo "[PICO Service] Starting: $PICO_PC_IP:$PICO_SERVICE_PORT"
    env \
      LD_LIBRARY_PATH="$PICO_ROOT:$PICO_ROOT/lib:$PICO_SDK_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
      QT_PLUGIN_PATH="$PICO_ROOT/plugins${QT_PLUGIN_PATH:+:$QT_PLUGIN_PATH}" \
      QT_QML_PATH="$PICO_ROOT/qml${QT_QML_PATH:+:$QT_QML_PATH}" \
      "$PICO_SERVICE" &
    service_pid=$!
    service_owned=1
fi


service_ready=0
for _ in $(seq 1 80); do
    if ss -ltn 2>/dev/null | grep -Eq ":[[:space:]]*${PICO_SERVICE_PORT}[[:space:]]"; then
        service_ready=1
        break
    fi
    if ! kill -0 "$service_pid" 2>/dev/null; then
        echo "[ERROR] PICO PC Service exited unexpectedly." >&2
        exit 3
    fi
    sleep 0.1
done
if [[ "$service_ready" -ne 1 ]]; then
    echo "[ERROR] PICO PC Service not listening on port $PICO_SERVICE_PORT after 8s." >&2
    exit 3
fi

echo "[PICO Service] Ready. Headset PC Service IP: $PICO_PC_IP"
echo "[PICO Service] If headset shows CONNECT_ERROR, tap Reconnect then CONNECT."
echo "[PICO] Starting dual-controller reader..."
echo "[PICO] Requirements: Head ON, Controller ON, Hand OFF, Send ON"
echo "[PICO] Press Ctrl+C to stop."


stdbuf -oL "$CONSOLE_DEMO" | python3 -u "$BRIDGE" "$@"

