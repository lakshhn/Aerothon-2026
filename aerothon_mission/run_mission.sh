#!/usr/bin/env bash
#
# Launch the Phase-1 autonomous mission. Assumes the sim is already running
# (./run_arena.sh in another shell) so the gz topics /arducam, /drone/rangefinder
# and the model servo are live, and PX4 SITL is offering MAVLink on udp 14540.
#
#   ./run_mission.sh
#
# This is PURE Gazebo-Transport + MAVSDK — no ROS in the loop, so we do NOT source
# /opt/ros. The gz Python bindings (apt: python3-gz-transport13 / python3-gz-msgs10)
# live on the default python3 path.
#
# Overrides:
#   AEROTHON_MAVLINK_URL="udp://:14540" ./run_mission.sh   # alt MAVLink endpoint
#   AEROTHON_VIZ=0 ./run_mission.sh                         # disable pipeline windows

set -u

# gz's Python message stubs are old-gencode and only load under protobuf's
# pure-Python runtime (MAVSDK needs a modern protobuf; this lets both coexist).
export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python

# ── Force NVIDIA RTX 3050 dGPU (PRIME Render Offload) ──────────────────────
# Ensures OpenCV highgui windows render on the dGPU, and PyTorch/YOLO inference
# uses the RTX 3050 CUDA cores instead of falling back to Intel iGPU or CPU.
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
export CUDA_VISIBLE_DEVICES=0
# ────────────────────────────────────────────────────────────────────────────

# Suppress OpenCV's Qt font-directory warnings (cosmetic — cv2 ships without fonts
# on Ubuntu 24.04's pip build; the Hershey built-in fonts work fine for overlays).
export QT_QPA_FONTDIR="/usr/share/fonts"
export SESSION_MANAGER=""

# Clean up any leftover mavsdk_server from a previous run
if pgrep -f "mavsdk_server" >/dev/null 2>&1; then
  pkill -9 -f "mavsdk_server" 2>/dev/null
  sleep 0.5
fi

# Run from the package PARENT dir so `python -m aerothon_mission.main` resolves.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$SCRIPT_DIR/.."

PYTHON_BIN="python3"
if [ -n "${VIRTUAL_ENV:-}" ] && [ -x "$VIRTUAL_ENV/bin/python3" ]; then
  PYTHON_BIN="$VIRTUAL_ENV/bin/python3"
elif [ -x "$SCRIPT_DIR/../../.venv/bin/python3" ]; then
  PYTHON_BIN="$SCRIPT_DIR/../../.venv/bin/python3"
elif [ -x "$SCRIPT_DIR/../.venv/bin/python3" ]; then
  PYTHON_BIN="$SCRIPT_DIR/../.venv/bin/python3"
elif [ -x "$SCRIPT_DIR/../../../.venv/bin/python3" ]; then
  PYTHON_BIN="$SCRIPT_DIR/../../../.venv/bin/python3"
fi

exec "$PYTHON_BIN" -m aerothon_mission.main

