#!/usr/bin/env bash
# ==============================================================================
# run_sender.sh — Ground Station Laptop Teleop Sender Launcher
# ==============================================================================
# Launches the background teleoperation keystroke sender alongside QGroundControl.
# Captures global hotkeys without root, rate limits commands to 5 Hz with 0ms stop,
# and transmits MAVLink 2.0 COMMAND_LONG (#31010) over UDP or telemetry radio serial.
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd -P)"

# Environment variables
export MAVLINK20="1"
export PYTHONUNBUFFERED="1"
export PYTHONPATH="$WORKSPACE_DIR:${PYTHONPATH:-}"

# ------------------------------------------------------------------------------
# 1. Multi-Tier Python 3 & Virtual Environment Discovery
# ------------------------------------------------------------------------------
PYTHON_BIN=""
if [ -n "${VIRTUAL_ENV:-}" ] && [ -x "$VIRTUAL_ENV/bin/python3" ]; then
    PYTHON_BIN="$VIRTUAL_ENV/bin/python3"
elif [ -x "$WORKSPACE_DIR/.venv/bin/python3" ]; then
    PYTHON_BIN="$WORKSPACE_DIR/.venv/bin/python3"
elif [ -x "$SCRIPT_DIR/.venv/bin/python3" ]; then
    PYTHON_BIN="$SCRIPT_DIR/.venv/bin/python3"
elif command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python3)"
fi

if [ -z "$PYTHON_BIN" ]; then
    echo "[ERROR] Python 3 interpreter not found. Please install Python 3 (>= 3.8)." >&2
    exit 1
fi

# ------------------------------------------------------------------------------
# 2. Dependency Verification
# ------------------------------------------------------------------------------
if ! "$PYTHON_BIN" -c "import pymavlink" >/dev/null 2>&1; then
    echo "[ERROR] Mandatory dependency 'pymavlink' is not installed." >&2
    echo "        Install via: $PYTHON_BIN -m pip install pymavlink" >&2
    exit 1
fi

HAS_PYNPUT=1
if ! "$PYTHON_BIN" -c "import pynput" >/dev/null 2>&1; then
    HAS_PYNPUT=0
fi

# ------------------------------------------------------------------------------
# 3. Display Server Diagnostics
# ------------------------------------------------------------------------------
FORCE_HEADLESS=0

if [ -z "${DISPLAY:-}" ]; then
    echo "[WARNING] No X11 DISPLAY detected (\$DISPLAY is empty)." >&2
    echo "          Background hotkey capture is unavailable in headless/SSH mode." >&2
    echo "          Switching automatically to interactive terminal CLI mode." >&2
    FORCE_HEADLESS=1
fi

if [ "${XDG_SESSION_TYPE:-}" = "wayland" ]; then
    echo "======================================================================" >&2
    echo "[WARNING] Wayland session detected (\$XDG_SESSION_TYPE=wayland)!" >&2
    echo "          Wayland restricts global background keystroke capture when" >&2
    echo "          QGroundControl has focus. If background keys do not register," >&2
    echo "          switch to 'Ubuntu on Xorg' at the login screen, or use CLI mode." >&2
    echo "======================================================================" >&2
fi

if [ "$HAS_PYNPUT" -eq 0 ] && [ "$FORCE_HEADLESS" -eq 0 ]; then
    echo "[WARNING] 'pynput' is not installed in the Python environment." >&2
    echo "          Background hotkey interception while QGC is focused will not work." >&2
    echo "          Install via: $PYTHON_BIN -m pip install pynput" >&2
    echo "          Defaulting to interactive CLI mode (--headless)." >&2
    FORCE_HEADLESS=1
fi

# ------------------------------------------------------------------------------
# 4. CLI Argument Parsing
# ------------------------------------------------------------------------------
ARGS=()
IS_DRY_RUN=0
IS_STEALTH=0

print_usage() {
    cat <<EOF
Usage: ./run_sender.sh [OPTIONS]

Options:
  --udp <HOST:PORT>     MAVLink UDP target (default: 127.0.0.1:14550)
  --serial <DEVICE>     Direct telemetry radio serial port (e.g. /dev/ttyUSB0)
  --baud <BAUD>         Telemetry radio baud rate (default: 57600)
  --stealth             Start in stealth mode (suppress QGC telemetry notifications)
  --dry-run             Run in simulation / dry-run mode
  --headless, --cli     Force interactive terminal CLI mode without X11
  --layout <MODE>       Keypad layout mode: 'aviation' (default) or 'vertical'
  -v, --verbose         Enable verbose debug logging
  -h, --help            Show this help message and exit
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            print_usage
            exit 0
            ;;
        --dry-run)
            IS_DRY_RUN=1
            ARGS+=("--dry-run")
            shift
            ;;
        --stealth)
            IS_STEALTH=1
            export TELEOP_STEALTH=1
            ARGS+=("--stealth")
            shift
            ;;
        --headless|--cli)
            FORCE_HEADLESS=1
            shift
            ;;
        --udp|--serial|--baud|--layout)
            if [[ $# -lt 2 || "$2" == --* ]]; then
                echo "[ERROR] Option '$1' requires an argument." >&2
                exit 2
            fi
            ARGS+=("$1" "$2")
            shift 2
            ;;
        -v|--verbose)
            ARGS+=("$1")
            shift
            ;;
        *)
            echo "[ERROR] Unrecognized argument: $1" >&2
            print_usage >&2
            exit 2
            ;;
    esac
done

if [ "$FORCE_HEADLESS" -eq 1 ]; then
    ARGS+=("--headless")
fi

# ------------------------------------------------------------------------------
# 5. Signal Trapping & Process Execution
# ------------------------------------------------------------------------------
CHILD_PID=""

cleanup() {
    local exit_code=$?
    # Ensure terminal echo and canonical mode are restored
    stty sane 2>/dev/null || true
    if [ -n "$CHILD_PID" ] && kill -0 "$CHILD_PID" 2>/dev/null; then
        kill -TERM "$CHILD_PID" 2>/dev/null || true
        wait "$CHILD_PID" 2>/dev/null || true
    fi
    exit $exit_code
}
trap cleanup EXIT INT TERM SIGHUP

echo "======================================================================"
echo " Starting Teleoperation Sender (manual_rpi)"
echo " Python:     $PYTHON_BIN"
echo " Headless:   $([ "$FORCE_HEADLESS" -eq 1 ] && echo "YES" || echo "NO (X11 Background Active)")"
echo " Stealth:    $([ "$IS_STEALTH" -eq 1 ] && echo "ACTIVE" || echo "INACTIVE (Test Mode INFO)")"
echo " Dry-Run:    $([ "$IS_DRY_RUN" -eq 1 ] && echo "YES" || echo "NO")"
echo "======================================================================"

"$PYTHON_BIN" -m manual_rpi.teleop_sender "${ARGS[@]}" &
CHILD_PID=$!
wait "$CHILD_PID"
