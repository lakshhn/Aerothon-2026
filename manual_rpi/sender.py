#!/usr/bin/env python3
"""
manual_rpi/sender.py — Laptop Background Keystroke Teleoperation Sender (PX4/QGC)
=================================================================================
Runs on the Ground Station laptop in a background terminal while QGroundControl (QGC)
has active window focus.

KEY CAPABILITIES:
1. Non-root global keystroke interceptor via `pynput.keyboard.Listener` on X11/desktop,
   with automated stdin interactive/scripting fallback for headless/container environments.
2. NumPad & Function Key resolution (NumLock-invariant across Linux/X11 and Windows):
   - Num 9 / PageUp / F3       : UP (Climb +0.5m)
   - Num 7 / PageDown / F4     : DOWN (Descend -0.5m)
   - Num 8 / Up / F9           : FORWARD (+1.0m)
   - Num 2 / Down / F10        : BACKWARD (-1.0m)
   - Num 4 / Left / F11        : LEFT (-0.5m)
   - Num 6 / Right / Shift+F11 : RIGHT (+0.5m)
   - Num 1 / End / F1          : YAW_LEFT (-15 deg CCW)
   - Num 3 / Next / F2         : YAW_RIGHT (+15 deg CW)
   - NumPad Enter / Space / Pause: STOP_HOVER (Brake & Hold Position)
   - NumPad . (Dec) / F7       : QR_LOCK (QR Reference Lock)
   - NumPad 5 / F8             : SKIP_PHASE (Force Next Phase)
   - Keypad '/' / F5           : ARM_DISARM (Toggle Motors)
   - Keypad '*' / F6           : LAND (Emergency Land)
   - NumPad 0 / F12            : PAYLOAD_DROP (Servo / Delivery Trigger)
   - Keypad '+' / Backspace    : TOGGLE_STEALTH (Toggle Stealth / Test Mode)
3. 5 Hz Rate Limiter & Debounce (0.18s) with 0ms Emergency STOP_HOVER override.
4. Rolling 16-bit sequence counter (1..65535) for telemetry deduplication.
5. MAVLink 2.0 COMMAND_LONG (MAV_CMD_USER_1 = 31010) addressing target_system=1 (Cube),
   target_component=191 (RPi5 companion computer).
6. 1 Hz GCS Heartbeat (sysid=255, compid=190, type=MAV_TYPE_GCS) for routing.
7. Telemetry transport over UDP (udpout:127.0.0.1:14550) or Serial (/dev/ttyUSB0).
"""

from __future__ import annotations

import argparse
from enum import IntEnum
import logging
import os
import select
import socket
import sys
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

# Enforce MAVLink 2.0 globally
os.environ["MAVLINK20"] = "1"

# Logging setup
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] [sender] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("manual_rpi.sender")

# Pymavlink loading
try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    PYMAVLINK_AVAILABLE = False

# Pynput loading with graceful fallback for headless/container environments
try:
    from pynput import keyboard
    PYNPUT_AVAILABLE = True
except (ImportError, Exception):
    keyboard = None
    PYNPUT_AVAILABLE = False


# ==============================================================================
# PROTOCOL CONSTANTS & ENUMERATIONS
# ==============================================================================

TARGET_SYSTEM_ID: int = 1               # Cube Orange flight controller (PX4)
TARGET_COMPONENT_ID: int = 191          # RPi5 companion computer (MAV_COMP_ID_ONBOARD_COMPUTER)
GCS_SYSID: int = 255                    # Ground Control Station system ID
GCS_COMPID: int = 190                   # Custom GCS teleop sender component ID

MAV_CMD_USER_1: int = 31010             # Custom MAVLink command ID
MAV_TYPE_GCS: int = 6                   # MAVLink GCS type
MAV_AUTOPILOT_INVALID: int = 8          # Autopilot invalid for GCS
MAV_STATE_ACTIVE: int = 4               # MAVLink system active state
COMMAND_CONFIRMATION: int = 0           # Unconfirmed real-time telemetry dispatch

DEFAULT_UDP_TARGET: str = "udpout:127.0.0.1:14550"
DEFAULT_SERIAL_PORT: str = "/dev/ttyUSB0"
DEFAULT_SERIAL_BAUD: int = 57600
KEY_DEBOUNCE_INTERVAL_S: float = 0.18   # Debounce / rate limiter interval (~5.5 Hz)
STOP_OVERRIDE_DELAY_S: float = 0.0      # Zero delay for emergency stop


class ActionCode(IntEnum):
    """Canonical action codes for manual teleoperation (1..15)."""
    UP = 1              # Climb (+0.5m)
    DOWN = 2            # Descend (-0.5m)
    LEFT = 3            # Move Left (-0.5m)
    RIGHT = 4           # Move Right (+0.5m)
    FORWARD = 5         # Move Forward (+1.0m)
    BACKWARD = 6        # Move Backward (-1.0m)
    YAW_LEFT = 7        # Yaw CCW (-15 deg / -20 deg/s)
    YAW_RIGHT = 8       # Yaw CW (+15 deg / +20 deg/s)
    STOP_HOVER = 9      # Emergency Stop / Active Hover
    QR_LOCK = 10        # QR Reference Lock
    SKIP_PHASE = 11     # Skip Autonomous Phase
    ARM_DISARM = 12     # Arm / Disarm Motors
    LAND = 13           # Precision Land
    PAYLOAD_DROP = 14   # Release Payload
    TOGGLE_STEALTH = 15 # Toggle Stealth / Test Mode


ACTION_NAMES: Dict[int, str] = {
    ActionCode.UP: "UP",
    ActionCode.DOWN: "DOWN",
    ActionCode.LEFT: "LEFT",
    ActionCode.RIGHT: "RIGHT",
    ActionCode.FORWARD: "FORWARD",
    ActionCode.BACKWARD: "BACKWARD",
    ActionCode.YAW_LEFT: "YAW_LEFT",
    ActionCode.YAW_RIGHT: "YAW_RIGHT",
    ActionCode.STOP_HOVER: "STOP_HOVER",
    ActionCode.QR_LOCK: "QR_LOCK",
    ActionCode.SKIP_PHASE: "SKIP_PHASE",
    ActionCode.ARM_DISARM: "ARM_DISARM",
    ActionCode.LAND: "LAND",
    ActionCode.PAYLOAD_DROP: "PAYLOAD_DROP",
    ActionCode.TOGGLE_STEALTH: "TOGGLE_STEALTH",
}

# Default metric parameters per action code
DEFAULT_ACTION_PARAMS: Dict[int, float] = {
    ActionCode.UP: 0.5,             # +0.5m ascend
    ActionCode.DOWN: 0.5,           # -0.5m descend
    ActionCode.LEFT: 0.5,           # -0.5m lateral left
    ActionCode.RIGHT: 0.5,          # +0.5m lateral right
    ActionCode.FORWARD: 1.0,        # +1.0m surge forward
    ActionCode.BACKWARD: 1.0,       # -1.0m surge backward
    ActionCode.YAW_LEFT: 15.0,      # -15 deg yaw CCW
    ActionCode.YAW_RIGHT: 15.0,     # +15 deg yaw CW
    ActionCode.STOP_HOVER: 0.0,
    ActionCode.QR_LOCK: 0.0,
    ActionCode.SKIP_PHASE: 0.0,
    ActionCode.ARM_DISARM: 0.0,
    ActionCode.LAND: 0.0,
    ActionCode.PAYLOAD_DROP: 0.0,
    ActionCode.TOGGLE_STEALTH: 0.0,
}


# ==============================================================================
# RATE LIMITER & SEQUENCE COUNTER
# ==============================================================================

class RateLimiter:
    """Thread-safe rate limiter with zero-latency emergency stop bypass."""

    def __init__(self, default_interval_s: float = KEY_DEBOUNCE_INTERVAL_S) -> None:
        self.default_interval_s = default_interval_s
        self.last_sent_times: Dict[int, float] = {}
        self.global_last_sent_time: float = 0.0
        self.lock = threading.Lock()

    def should_allow(self, action_id: int) -> bool:
        with self.lock:
            now = time.time()
            # Emergency STOP_HOVER (9) immediately bypasses rate limiting
            if action_id == ActionCode.STOP_HOVER:
                self.last_sent_times[action_id] = now
                self.global_last_sent_time = now
                return True

            last_action_time = self.last_sent_times.get(action_id, 0.0)
            if (now - last_action_time) < self.default_interval_s:
                return False

            self.last_sent_times[action_id] = now
            self.global_last_sent_time = now
            return True

    def reset(self) -> None:
        with self.lock:
            self.last_sent_times.clear()
            self.global_last_sent_time = 0.0


class SequenceCounter:
    """Thread-safe 16-bit rolling sequence counter (1..65535)."""

    def __init__(self, start: int = 1) -> None:
        self.current = start
        self.lock = threading.Lock()

    def next_seq(self) -> int:
        with self.lock:
            val = self.current
            self.current = 1 if self.current >= 65535 else self.current + 1
            return val

    def peek(self) -> int:
        with self.lock:
            return self.current

    def reset(self, start: int = 1) -> None:
        with self.lock:
            self.current = start


# ==============================================================================
# KEY RESOLVER
# ==============================================================================

# X11 Virtual Key Codes for Linux Keypad
VK_KP_0: int = 65456
VK_KP_1: int = 65457
VK_KP_2: int = 65458
VK_KP_3: int = 65459
VK_KP_4: int = 65460
VK_KP_5: int = 65461
VK_KP_6: int = 65462
VK_KP_7: int = 65463
VK_KP_8: int = 65464
VK_KP_9: int = 65465
VK_KP_DECIMAL: int = 65454
VK_KP_DIVIDE: int = 65455
VK_KP_MULTIPLY: int = 65450
VK_KP_ADD: int = 65451
VK_KP_SUBTRACT: int = 65453
VK_KP_ENTER: int = 65421

# Windows Virtual Key Codes
WIN_VK_NUMPAD0: int = 96
WIN_VK_NUMPAD1: int = 97
WIN_VK_NUMPAD2: int = 98
WIN_VK_NUMPAD3: int = 99
WIN_VK_NUMPAD4: int = 100
WIN_VK_NUMPAD5: int = 101
WIN_VK_NUMPAD6: int = 102
WIN_VK_NUMPAD7: int = 103
WIN_VK_NUMPAD8: int = 104
WIN_VK_NUMPAD9: int = 105
WIN_VK_MULTIPLY: int = 106
WIN_VK_ADD: int = 107
WIN_VK_SUBTRACT: int = 109
WIN_VK_DECIMAL: int = 110
WIN_VK_DIVIDE: int = 111

VK_TO_ACTION: Dict[int, ActionCode] = {
    VK_KP_1: ActionCode.YAW_LEFT,
    VK_KP_2: ActionCode.BACKWARD,
    VK_KP_3: ActionCode.YAW_RIGHT,
    VK_KP_4: ActionCode.LEFT,
    VK_KP_5: ActionCode.SKIP_PHASE,
    VK_KP_6: ActionCode.RIGHT,
    VK_KP_7: ActionCode.DOWN,
    VK_KP_8: ActionCode.FORWARD,
    VK_KP_9: ActionCode.UP,
    VK_KP_0: ActionCode.PAYLOAD_DROP,
    VK_KP_DECIMAL: ActionCode.QR_LOCK,
    VK_KP_DIVIDE: ActionCode.ARM_DISARM,
    VK_KP_MULTIPLY: ActionCode.LAND,
    VK_KP_ADD: ActionCode.TOGGLE_STEALTH,
    VK_KP_SUBTRACT: ActionCode.DOWN,
    VK_KP_ENTER: ActionCode.STOP_HOVER,
    # Windows mappings
    WIN_VK_NUMPAD1: ActionCode.YAW_LEFT,
    WIN_VK_NUMPAD2: ActionCode.BACKWARD,
    WIN_VK_NUMPAD3: ActionCode.YAW_RIGHT,
    WIN_VK_NUMPAD4: ActionCode.LEFT,
    WIN_VK_NUMPAD5: ActionCode.SKIP_PHASE,
    WIN_VK_NUMPAD6: ActionCode.RIGHT,
    WIN_VK_NUMPAD7: ActionCode.DOWN,
    WIN_VK_NUMPAD8: ActionCode.FORWARD,
    WIN_VK_NUMPAD9: ActionCode.UP,
    WIN_VK_NUMPAD0: ActionCode.PAYLOAD_DROP,
    WIN_VK_DECIMAL: ActionCode.QR_LOCK,
    WIN_VK_DIVIDE: ActionCode.ARM_DISARM,
    WIN_VK_MULTIPLY: ActionCode.LAND,
    WIN_VK_ADD: ActionCode.TOGGLE_STEALTH,
    WIN_VK_SUBTRACT: ActionCode.DOWN,
}

CHAR_TO_ACTION: Dict[str, ActionCode] = {
    "1": ActionCode.YAW_LEFT,
    "2": ActionCode.BACKWARD,
    "3": ActionCode.YAW_RIGHT,
    "4": ActionCode.LEFT,
    "5": ActionCode.SKIP_PHASE,
    "6": ActionCode.RIGHT,
    "7": ActionCode.DOWN,
    "8": ActionCode.FORWARD,
    "9": ActionCode.UP,
    "0": ActionCode.PAYLOAD_DROP,
    ".": ActionCode.QR_LOCK,
    "/": ActionCode.ARM_DISARM,
    "*": ActionCode.LAND,
    "+": ActionCode.TOGGLE_STEALTH,
    "-": ActionCode.DOWN,
}

SPECIAL_NAME_TO_ACTION: Dict[str, ActionCode] = {
    "f1": ActionCode.YAW_LEFT,
    "f2": ActionCode.YAW_RIGHT,
    "f3": ActionCode.UP,
    "f4": ActionCode.DOWN,
    "f5": ActionCode.ARM_DISARM,
    "f6": ActionCode.LAND,
    "f7": ActionCode.QR_LOCK,
    "f8": ActionCode.SKIP_PHASE,
    "f9": ActionCode.FORWARD,
    "f10": ActionCode.BACKWARD,
    "f11": ActionCode.LEFT,
    "f12": ActionCode.PAYLOAD_DROP,
    "page_up": ActionCode.UP,
    "page_down": ActionCode.DOWN,
    "home": ActionCode.DOWN,
    "end": ActionCode.YAW_LEFT,
    "up": ActionCode.FORWARD,
    "down": ActionCode.BACKWARD,
    "left": ActionCode.LEFT,
    "right": ActionCode.RIGHT,
    "space": ActionCode.STOP_HOVER,
    "pause": ActionCode.STOP_HOVER,
    "enter": ActionCode.STOP_HOVER,
    "backspace": ActionCode.TOGGLE_STEALTH,
    "insert": ActionCode.PAYLOAD_DROP,
    "delete": ActionCode.QR_LOCK,
}


def resolve_key(key: Any, shift_pressed: bool = False) -> Optional[ActionCode]:
    """Resolve an incoming key event to an ActionCode in a NumLock-invariant manner."""
    if key is None:
        return None

    # Shift+F11 override -> RIGHT
    key_name = getattr(key, "name", None)
    if shift_pressed and key_name == "f11":
        return ActionCode.RIGHT

    # 1. Virtual Keycode match (X11 / Windows keypad)
    vk = getattr(key, "vk", None)
    if vk is not None and vk in VK_TO_ACTION:
        return VK_TO_ACTION[vk]

    # 2. Character match ('0'..'9', '.', '+', etc.)
    char = getattr(key, "char", None)
    if char is not None and char in CHAR_TO_ACTION:
        return CHAR_TO_ACTION[char]

    # 3. Special Key Name match (f1..f12, space, pause, etc.)
    if key_name and key_name in SPECIAL_NAME_TO_ACTION:
        return SPECIAL_NAME_TO_ACTION[key_name]

    # 4. String representation match
    key_str = str(key).lower().replace("'", "").replace("key.", "")
    if key_str in SPECIAL_NAME_TO_ACTION:
        return SPECIAL_NAME_TO_ACTION[key_str]
    if key_str in CHAR_TO_ACTION:
        return CHAR_TO_ACTION[key_str]

    return None


# ==============================================================================
# TELEOP SENDER IMPLEMENTATION
# ==============================================================================

class TeleopSender:
    """Ground Station background teleoperation keystroke dispatcher."""

    def __init__(
        self,
        target: str = DEFAULT_UDP_TARGET,
        serial_port: Optional[str] = None,
        serial_baud: int = DEFAULT_SERIAL_BAUD,
        stealth_mode: bool = False,
        sysid: int = GCS_SYSID,
        compid: int = GCS_COMPID,
        target_sysid: int = TARGET_SYSTEM_ID,
        target_compid: int = TARGET_COMPONENT_ID,
        rate_limit_interval: float = KEY_DEBOUNCE_INTERVAL_S,
    ) -> None:
        self.target = target
        self.serial_port = serial_port
        self.serial_baud = serial_baud
        self.stealth_mode = stealth_mode
        self.sysid = sysid
        self.compid = compid
        self.target_sysid = target_sysid
        self.target_compid = target_compid

        self.rate_limiter = RateLimiter(rate_limit_interval)
        self.sequence_counter = SequenceCounter()
        self.mav_link: Optional[Any] = None

        self._running = False
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._listener: Optional[Any] = None
        self._shift_pressed = False
        self._lock = threading.Lock()

        # Telemetry metrics
        self.packets_sent: int = 0
        self.last_action_sent: Optional[ActionCode] = None

    def connect(self) -> bool:
        """Establish MAVLink connection via UDP or Serial."""
        if not PYMAVLINK_AVAILABLE:
            log.warning("pymavlink not installed. Running in mock/dry-run mode.")
            return True

        conn_str = f"serial:{self.serial_port}:{self.serial_baud}" if self.serial_port else self.target
        log.info(f"Connecting MAVLink teleop channel to {conn_str}...")
        try:
            self.mav_link = mavutil.mavlink_connection(
                conn_str,
                source_system=self.sysid,
                source_component=self.compid,
            )
            log.info("MAVLink link established successfully.")
            return True
        except Exception as e:
            log.error(f"Failed to connect MAVLink link: {e}")
            return False

    def start_heartbeat(self) -> None:
        """Launch 1 Hz GCS Heartbeat background broadcaster."""
        def _heartbeat_worker():
            log.info("GCS 1 Hz Heartbeat worker started.")
            while self._running:
                if self.mav_link is not None:
                    try:
                        self.mav_link.mav.heartbeat_send(
                            MAV_TYPE_GCS,
                            MAV_AUTOPILOT_INVALID,
                            0, 0,
                            MAV_STATE_ACTIVE,
                        )
                    except Exception as e:
                        log.debug(f"Heartbeat send error: {e}")
                time.sleep(1.0)
            log.info("GCS Heartbeat worker stopped.")

        self._heartbeat_thread = threading.Thread(target=_heartbeat_worker, daemon=True)
        self._heartbeat_thread.start()

    def send_action(self, action: ActionCode, param_val: Optional[float] = None) -> bool:
        """Encode and dispatch MAVLink teleop command for an action code."""
        if not self.rate_limiter.should_allow(int(action)):
            log.debug(f"Action {action.name} dropped by rate limiter.")
            return False

        if param_val is None:
            param_val = DEFAULT_ACTION_PARAMS.get(int(action), 0.0)

        seq = self.sequence_counter.next_seq()
        stealth_flag = 1.0 if self.stealth_mode else 0.0

        if self.mav_link is not None:
            try:
                # 1. Primary MAVLink COMMAND_LONG (31010)
                self.mav_link.mav.command_long_send(
                    self.target_sysid,
                    self.target_compid,
                    MAV_CMD_USER_1,
                    COMMAND_CONFIRMATION,
                    float(int(action)),  # param1 = ActionCode
                    float(param_val),    # param2 = Metric parameter (+0.5, etc.)
                    float(seq),          # param3 = 16-bit sequence number
                    float(stealth_flag), # param4 = Stealth mode flag
                    0.0, 0.0, 0.0,
                )
                # 2. Secondary diagnostic NAMED_VALUE_INT
                try:
                    self.mav_link.mav.named_value_int_send(
                        int(time.time() * 1000) & 0xFFFFFFFF,
                        b"KEY_CMD\x00\x00\x00\x00",
                        int(action),
                    )
                except Exception:
                    pass
            except Exception as e:
                log.error(f"Error dispatching MAVLink command: {e}")
                return False

        with self._lock:
            self.packets_sent += 1
            self.last_action_sent = action

        mode_str = "STEALTH" if self.stealth_mode else "TEST"
        log.info(
            f"TX -> [Action: {action.name:<14} (id={int(action):02d})] "
            f"Param={param_val:+.2f} | Seq={seq:<5} | Mode={mode_str}"
        )
        return True

    def toggle_stealth(self) -> bool:
        """Toggle stealth mode state dynamically."""
        self.stealth_mode = not self.stealth_mode
        state = "ENABLED (ZERO STATUSTEXT)" if self.stealth_mode else "DISABLED (TEST INFO ACTIVE)"
        log.info(f"*** STEALTH MODE TOGGLED: {state} ***")
        # Also dispatch TOGGLE_STEALTH command to companion computer
        self.send_action(ActionCode.TOGGLE_STEALTH, 1.0 if self.stealth_mode else 0.0)
        return self.stealth_mode

    def on_key_press(self, key: Any) -> None:
        """Handle pynput key press event."""
        # Shift key tracking
        key_name = getattr(key, "name", None)
        if key_name in ("shift", "shift_l", "shift_r"):
            self._shift_pressed = True
            return

        action = resolve_key(key, self._shift_pressed)
        if action is not None:
            if action == ActionCode.TOGGLE_STEALTH:
                self.toggle_stealth()
            else:
                self.send_action(action)

    def on_key_release(self, key: Any) -> None:
        """Handle pynput key release event."""
        key_name = getattr(key, "name", None)
        if key_name in ("shift", "shift_l", "shift_r"):
            self._shift_pressed = False

    def start_listener(self) -> None:
        """Start global keyboard hook or fall back to non-blocking stdin reader."""
        self._running = True
        self.start_heartbeat()

        if PYNPUT_AVAILABLE and os.environ.get("DISPLAY") is not None:
            try:
                log.info("Starting global pynput keyboard listener...")
                self._listener = keyboard.Listener(
                    on_press=self.on_key_press,
                    on_release=self.on_key_release,
                )
                self._listener.start()
                log.info("Global listener ACTIVE. Focus QGroundControl; Function & NumPad keys are active.")
                return
            except Exception as e:
                log.warning(f"Could not initialize pynput keyboard hook ({e}). Falling back to CLI.")

        # Fallback interactive terminal loop
        log.info("Interactive CLI mode active. Press keys (1-9, Space=Stop, +=Stealth, q=Quit):")

    def run_interactive_cli(self) -> None:
        """Read keystrokes from stdin in headless or fallback environments."""
        import tty
        import termios

        old_settings = None
        try:
            if sys.stdin.isatty():
                old_settings = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())

            while self._running:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if not rlist:
                    continue
                ch = sys.stdin.read(1)
                if ch in ("q", "Q", "\x03"):  # Quit or Ctrl+C
                    log.info("Quit requested via terminal.")
                    break
                if ch == " ":
                    self.send_action(ActionCode.STOP_HOVER)
                elif ch in ("+", "="):
                    self.toggle_stealth()
                elif ch in CHAR_TO_ACTION:
                    action = CHAR_TO_ACTION[ch]
                    self.send_action(action)
        finally:
            if old_settings and sys.stdin.isatty():
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def stop(self) -> None:
        """Stop listener, heartbeat, and close connection cleanly."""
        self._running = False
        if self._listener is not None:
            try:
                self._listener.stop()
            except Exception:
                pass
            self._listener = None
        if self._heartbeat_thread is not None:
            self._heartbeat_thread.join(timeout=1.5)
            self._heartbeat_thread = None
        if self.mav_link is not None:
            try:
                self.mav_link.close()
            except Exception:
                pass
            self.mav_link = None
        log.info("Teleop sender terminated gracefully.")


# ==============================================================================
# MAIN ENTRYPOINT
# ==============================================================================

def main() -> None:
    parser = argparse.ArgumentParser(description="Laptop Background Teleoperation Sender")
    parser.add_argument("--target", default=DEFAULT_UDP_TARGET, help="MAVLink target (e.g. udpout:127.0.0.1:14550)")
    parser.add_argument("--serial", default=None, help="Direct serial port (e.g. /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=DEFAULT_SERIAL_BAUD, help="Serial baud rate (default 57600)")
    parser.add_argument("--stealth", action="store_true", help="Start immediately in stealth mode")
    parser.add_argument("--rate-limit", type=float, default=KEY_DEBOUNCE_INTERVAL_S, help="Debounce rate limit (s)")
    args = parser.parse_args()

    sender = TeleopSender(
        target=args.target,
        serial_port=args.serial,
        serial_baud=args.baud,
        stealth_mode=args.stealth,
        rate_limit_interval=args.rate_limit,
    )

    if not sender.connect():
        sys.exit(1)

    sender.start_listener()

    try:
        if sender._listener is not None:
            while sender._running:
                time.sleep(0.5)
        else:
            sender.run_interactive_cli()
    except KeyboardInterrupt:
        log.info("Interrupted by user.")
    finally:
        sender.stop()


if __name__ == "__main__":
    main()
