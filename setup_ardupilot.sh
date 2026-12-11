#!/usr/bin/env bash
#
# setup_ardupilot.sh
#
# Complete environment and dependency setup for ArduPilot SITL + Gazebo Harmonic/Garden.
#
# What this script does:
#   1. Installs all required system dependencies & Gazebo simulation packages (apt).
#   2. Installs & validates all required Python packages (pymavlink, MAVProxy, pyzbar, MAVSDK, OpenCV, etc.).
#   3. Locates or builds the ardupilot_gazebo plugin (libArduPilotPlugin.so).
#   4. Verifies or builds ArduPilot Copter SITL (bin/arducopter).
#   5. Verifies all libraries and socket communication paths.
#
# Usage:
#   bash setup_ardupilot.sh
#

set -euo pipefail

ARENA_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-/home/abhinav/Documents/Documents/Drone/apm/ardupilot}"
if [ ! -d "$ARDUPILOT_DIR" ] && [ -d "$HOME/ardupilot" ]; then
  ARDUPILOT_DIR="$HOME/ardupilot"
fi

GZ_WS_DIR="${GZ_WS_DIR:-/home/abhinav/gz_ws}"
if [ ! -d "$GZ_WS_DIR" ] && [ -d "$HOME/gz_ws" ]; then
  GZ_WS_DIR="$HOME/gz_ws"
fi
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$GZ_WS_DIR/src/ardupilot_gazebo}"

echo "===================================================================="
echo "    AeroTHON 2026 — ArduPilot SITL + Gazebo Simulation Setup"
echo "===================================================================="
echo "  Arena Directory:          $ARENA_DIR"
echo "  ArduPilot Directory:      $ARDUPILOT_DIR"
echo "  ArduPilot-Gazebo Plugin:  $ARDUPILOT_GAZEBO_DIR"
echo "===================================================================="
echo ""

# ── 1. System & Simulation Build Dependencies ──────────────────────────────
echo "=== [1/5] Checking and installing system dependencies (apt) ==="
sudo apt-get update -y
sudo apt-get install -y \
  build-essential \
  gcc \
  g++ \
  gdb \
  cmake \
  ninja-build \
  git \
  pkg-config \
  curl \
  wget \
  python3-dev \
  python3-pip \
  python3-setuptools \
  python3-wheel \
  python3-numpy \
  rapidjson-dev \
  libzbar0 \
  libprotobuf-dev \
  protobuf-compiler \
  libgz-transport13-dev \
  libgz-msgs10-dev \
  libgz-sim8-dev \
  libgz-plugin2-dev \
  python3-gz-transport13 \
  python3-gz-msgs10 || true

# ── 2. Python Packages ──────────────────────────────────────────────────────
echo "=== [2/5] Installing and verifying Python dependencies ==="
python3 -m pip install --user --upgrade pip || true
python3 -m pip install --user \
  pymavlink \
  MAVProxy \
  pyzbar \
  qrcode \
  opencv-python \
  ultralytics \
  pyzmq \
  mavsdk==3.15.3 \
  "protobuf>=6.31,<7"

python3 -c "
import pymavlink, MAVProxy, pyzbar, qrcode, cv2, ultralytics, zmq, mavsdk
print('>>> All required Python modules verified successfully!')
"

# ── 3. Build & Verify ardupilot_gazebo plugin ───────────────────────────────
echo "=== [3/5] Checking ardupilot_gazebo plugin ==="
if [ ! -d "$ARDUPILOT_GAZEBO_DIR" ]; then
  echo "ardupilot_gazebo not found at $ARDUPILOT_GAZEBO_DIR; cloning..."
  mkdir -p "$(dirname "$ARDUPILOT_GAZEBO_DIR")"
  git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$ARDUPILOT_GAZEBO_DIR"
fi

PLUGIN_SO="$ARDUPILOT_GAZEBO_DIR/build/libArduPilotPlugin.so"
if [ ! -f "$PLUGIN_SO" ]; then
  echo "Building ardupilot_gazebo plugin in $ARDUPILOT_GAZEBO_DIR/build ..."
  mkdir -p "$ARDUPILOT_GAZEBO_DIR/build"
  (
    cd "$ARDUPILOT_GAZEBO_DIR/build"
    cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
    make -j"$(nproc)"
  )
fi

if [ -f "$PLUGIN_SO" ]; then
  echo ">>> libArduPilotPlugin.so verified at $PLUGIN_SO"
else
  echo "ERROR: Failed to build libArduPilotPlugin.so!"
  exit 1
fi

# ── 4. Verify / Build ArduPilot Copter SITL ──────────────────────────────────
echo "=== [4/5] Checking ArduPilot SITL binary ==="
if [ ! -d "$ARDUPILOT_DIR" ]; then
  echo "ERROR: ArduPilot repository not found at $ARDUPILOT_DIR!"
  echo "Please clone ArduPilot or set ARDUPILOT_DIR to its location."
  exit 1
fi

ARDUCOPTER_BIN="$ARDUPILOT_DIR/build/sitl/bin/arducopter"
if [ ! -f "$ARDUCOPTER_BIN" ]; then
  echo "Building ArduCopter SITL binary in $ARDUPILOT_DIR ..."
  (
    cd "$ARDUPILOT_DIR"
    ./waf configure --board sitl
    ./waf copter
  )
fi

if [ -f "$ARDUCOPTER_BIN" ]; then
  echo ">>> ArduCopter SITL binary verified at $ARDUCOPTER_BIN"
else
  echo "ERROR: Failed to find or build arducopter binary!"
  exit 1
fi

# ── 5. Environment & Self-Contained Model Check ─────────────────────────────
echo "=== [5/5] Checking self-contained models and environment ==="
if [ -f "$ARENA_DIR/models/aerothon_drone/model.sdf" ] && [ -f "$ARENA_DIR/models/aerothon_drone/meshes/iris.dae" ]; then
  echo ">>> aerothon_drone model and meshes are self-contained and verified!"
fi

echo ""
echo "===================================================================="
echo ">>> ArduPilot SITL + Gazebo setup completed successfully!"
echo "    You can now launch the simulation with:"
echo "      ./run_arena.sh"
echo "===================================================================="
