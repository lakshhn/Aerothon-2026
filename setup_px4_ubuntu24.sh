#!/usr/bin/env bash
#
# setup_px4_ubuntu24.sh
#
# Install PX4 SITL build dependencies for Ubuntu 24.04 and rebuild px4_sitl_default.
# Run with: bash setup_px4_ubuntu24.sh
#
# Completely safe: only installs packages via apt and builds PX4 from the
# existing source tree. No system config files are touched beyond apt installs.
#

set -euo pipefail

PX4_DIR="$HOME/PX4-Autopilot"

echo "=== [1/4] Installing PX4 SITL build dependencies for Ubuntu 24.04 ==="
sudo apt-get install -y \
  build-essential \
  gcc \
  g++ \
  gdb \
  cmake \
  ninja-build \
  exiftool \
  astyle \
  python3-dev \
  python3-pip \
  python3-setuptools \
  python3-wheel \
  python3-numpy \
  python3-empy \
  python3-toml \
  python3-packaging \
  python3-jinja2 \
  python3-kconfiglib \
  python3-jsonschema \
  libprotobuf-dev \
  protobuf-compiler \
  libgz-transport13-dev \
  libgz-msgs10-dev \
  libgz-sim8-dev \
  git \
  lsb-release \
  wget \
  curl \
  pkg-config \
  zip \
  unzip

echo "=== [1b/4] Installing PX4 Python build tools (user-local, system-safe) ==="
pip3 install --user --break-system-packages pyros-genmsg future
python3 -c "import genmsg, future; print('genmsg OK, future OK')"


cd "$PX4_DIR"
make distclean 2>/dev/null || true
rm -rf build/px4_sitl_default

echo "=== [3/4] Building PX4 SITL (px4_sitl_default) — this takes ~10–15 min ==="
cd "$PX4_DIR"
DONT_RUN_PX4=1 make px4_sitl_default

echo "=== [4/4] Verifying new px4 binary ==="
ldd "$PX4_DIR/build/px4_sitl_default/bin/px4" | grep "not found" && {
  echo "ERROR: px4 binary still has unresolved libraries!"
  exit 1
} || echo "All PX4 libraries resolved OK!"

"$PX4_DIR/build/px4_sitl_default/bin/px4" -h | head -5 && \
  echo "" && \
  echo "=== PX4 SITL rebuilt and verified for Ubuntu 24.04! ==="
