#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_ROOT="${1:-$HOME/unitree_sdk2}"

INC_SDK="$SDK_ROOT/include"
INC_TP="$SDK_ROOT/thirdparty/include"
LIB_DIR="$SDK_ROOT/thirdparty/lib/x86_64"
SDK_LIB="$SDK_ROOT/lib/x86_64/libunitree_sdk2.a"

if [ ! -d "$INC_SDK" ] || [ ! -f "$SDK_LIB" ]; then
    echo "ERROR: unitree_sdk2 not found under $SDK_ROOT"
    echo "Usage: $0 [SDK_ROOT]  (default: ~/unitree_sdk2)"
    echo "Build unitree_sdk2 first: cd \$SDK_ROOT && mkdir -p build && cd build && cmake .. && make"
    exit 1
fi

CXX_FLAGS=(-std=c++17 -O3 -I"$INC_SDK" -I"$INC_TP" -I"$INC_TP/ddscxx")
LD_FLAGS=(-L"$LIB_DIR" -Wl,-rpath,"$LIB_DIR" "$SDK_LIB" -lddsc -lddscxx)

g++ "${CXX_FLAGS[@]}" "$SCRIPT_DIR/r1_arm_json_bridge.cpp" \
    -o "$SCRIPT_DIR/r1_arm_json_bridge" "${LD_FLAGS[@]}"
echo "[OK] r1_arm_json_bridge -> $SCRIPT_DIR/r1_arm_json_bridge"

g++ "${CXX_FLAGS[@]}" "$SCRIPT_DIR/r1_dds_bridge.cpp" \
    -o "$SCRIPT_DIR/r1_dds_bridge" "${LD_FLAGS[@]}"
echo "[OK] r1_dds_bridge -> $SCRIPT_DIR/r1_dds_bridge"
