"""
manual_rpi/config.py — Central Protocol Definitions and Configuration
=====================================================================
Single source of truth for MAVLink constants, action codes, flight dynamics,
coordinate frame bitmasks, key mappings, rate limiters, sequence tracking,
network endpoints, serial interfaces, and dynamic stealth logging.
"""

from __future__ import annotations

import glob
import os
import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, Dict, Optional, Tuple

# Enforce MAVLink 2.0 protocol globally
os.environ["MAVLINK20"] = "1"


# ==============================================================================
# 1. MAVLINK 2.0 PROTOCOL & SYSTEM IDENTIFIERS
# ==============================================================================

MAVLINK_VERSION: int = 2
MAV_CMD_USER_1: int = 31010             # Custom command ID for teleop dispatch
MAV_CMD_DO_SET_MODE: int = 176          # PX4 flight mode switch command
PX4_CUSTOM_MODE_OFFBOARD: int = 6       # PX4 Offboard flight mode index

# Target addressing: Cube Orange Autopilot & Companion Computer
TARGET_SYSTEM_ID: int = 1               # Cube Orange flight controller (PX4)
TARGET_COMPONENT_ID: int = 191          # RPi5 companion computer (MAV_COMP_ID_ONBOARD_COMPUTER)

# Ground Station Laptop Sender
GCS_SYSID: int = 255                    # Standard Ground Control Station system ID
GCS_COMPID: int = 190                   # Custom GCS teleop sender component ID
SENDER_SYSID: int = 255                 # Alias matching ProtocolContract
SENDER_COMPID: int = 190                # Alias matching ProtocolContract
SENDER_SYSTEM_ID: int = 255             # Alias for GCS_SYSID
SENDER_COMPONENT_ID: int = 190          # Alias for GCS_COMPID
DEFAULT_SENDER_SYSID: int = 255         # Alias for GCS_SYSID
DEFAULT_SENDER_COMPID: int = 190        # Alias for GCS_COMPID

# Air Vehicle Companion Computer (RPi5)
COMPANION_SYSID: int = 1                # RPi5 companion computer system ID
COMPANION_COMPID: int = 191             # RPi5 companion computer component ID
RPI5_SYSID: int = 1                     # Alias for COMPANION_SYSID
RPI5_COMPID: int = 191                  # Alias for COMPANION_COMPID
COMPANION_SYSTEM_ID: int = 1            # Alias for COMPANION_SYSID
COMPANION_COMPONENT_ID: int = 191       # Alias for COMPANION_COMPID

# Flight Controller Autopilot (Cube Orange)
AUTOPILOT_SYSID: int = 1                # Cube Orange flight controller system ID
AUTOPILOT_COMPID: int = 1               # Cube Orange flight controller component ID
CUBE_SYSID: int = 1                     # Alias for AUTOPILOT_SYSID
CUBE_COMPID: int = 1                    # Alias for AUTOPILOT_COMPID

# Command Long Confirmation flag
COMMAND_CONFIRMATION: int = 0           # Unconfirmed real-time command dispatch

# Secondary diagnostic message
NAMED_VALUE_INT_NAME: bytes = b"KEY_CMD\x00"

# MAVLink Types for Heartbeat
MAV_TYPE_GCS: int = 6                   # MAVLink GCS type
MAV_TYPE_ONBOARD_CONTROLLER: int = 18   # MAVLink Onboard companion controller type
MAV_TYPE_QUADROTOR: int = 2             # MAVLink Multirotor / Quadrotor
MAV_AUTOPILOT_INVALID: int = 8          # Autopilot type invalid (used by GCS & companion)
MAV_AUTOPILOT_PX4: int = 12             # PX4 Autopilot identifier
MAV_STATE_ACTIVE: int = 4               # MAVLink Active system state


# ==============================================================================
# 2. ACTION CODE ENUMERATION & CANONICAL REGISTRY
# ==============================================================================

class ActionCode(IntEnum):
    """Canonical action codes for manual teleoperation (1..15)."""
    CMD_FORWARD = 1                     # Pitch forward (+1.0m, +1.0 m/s)
    CMD_BACKWARD = 2                    # Pitch backward (-1.0m, -1.0 m/s)
    CMD_LEFT = 3                        # Roll left (-0.5m, -0.5 m/s)
    CMD_RIGHT = 4                       # Roll right (+0.5m, +0.5 m/s)
    CMD_CLIMB = 5                       # Ascend / altitude up (+0.5m, -0.5 m/s in NED Z)
    CMD_DESCEND = 6                     # Descend / altitude down (-0.5m, +0.5 m/s in NED Z)
    CMD_YAW_LEFT = 7                    # Rotate CCW (-15 deg, -20 deg/s)
    CMD_YAW_RIGHT = 8                   # Rotate CW (+15 deg, +20 deg/s)
    CMD_STOP_HOVER = 9                  # Emergency stop / active zero-velocity hover brake
    CMD_SKIP_PHASE = 10                 # Advance autonomous mission phase
    CMD_PAYLOAD_DROP = 11               # Actuate payload servo / release winch (AUX 9)
    CMD_QR_LOCK = 12                    # Align / lock camera on visual QR marker
    CMD_ARM_DISARM = 13                 # Arm / Disarm safety toggle
    CMD_LAND = 14                       # Precision landing descent
    CMD_TOGGLE_STEALTH = 15             # Dynamic toggle: Test Mode vs Stealth Mode


# Top-level action code constants
CMD_FORWARD: ActionCode = ActionCode.CMD_FORWARD
CMD_BACKWARD: ActionCode = ActionCode.CMD_BACKWARD
CMD_LEFT: ActionCode = ActionCode.CMD_LEFT
CMD_RIGHT: ActionCode = ActionCode.CMD_RIGHT
CMD_CLIMB: ActionCode = ActionCode.CMD_CLIMB
CMD_DESCEND: ActionCode = ActionCode.CMD_DESCEND
CMD_UP: ActionCode = ActionCode.CMD_CLIMB           # Backward compatibility alias
CMD_DOWN: ActionCode = ActionCode.CMD_DESCEND       # Backward compatibility alias
CMD_YAW_LEFT: ActionCode = ActionCode.CMD_YAW_LEFT
CMD_YAW_RIGHT: ActionCode = ActionCode.CMD_YAW_RIGHT
CMD_STOP_HOVER: ActionCode = ActionCode.CMD_STOP_HOVER
CMD_SKIP_PHASE: ActionCode = ActionCode.CMD_SKIP_PHASE
CMD_PAYLOAD_DROP: ActionCode = ActionCode.CMD_PAYLOAD_DROP
CMD_QR_LOCK: ActionCode = ActionCode.CMD_QR_LOCK
CMD_ARM_DISARM: ActionCode = ActionCode.CMD_ARM_DISARM
CMD_LAND: ActionCode = ActionCode.CMD_LAND
CMD_TOGGLE_STEALTH: ActionCode = ActionCode.CMD_TOGGLE_STEALTH

# Human-readable string names for each ActionCode
ACTION_NAMES: Dict[int, str] = {
    CMD_FORWARD: "FORWARD",
    CMD_BACKWARD: "BACKWARD",
    CMD_LEFT: "LEFT",
    CMD_RIGHT: "RIGHT",
    CMD_CLIMB: "CLIMB",
    CMD_DESCEND: "DESCEND",
    CMD_YAW_LEFT: "YAW_LEFT",
    CMD_YAW_RIGHT: "YAW_RIGHT",
    CMD_STOP_HOVER: "STOP_HOVER",
    CMD_SKIP_PHASE: "SKIP_PHASE",
    CMD_PAYLOAD_DROP: "PAYLOAD_DROP",
    CMD_QR_LOCK: "QR_LOCK",
    CMD_ARM_DISARM: "ARM_DISARM",
    CMD_LAND: "LAND",
    CMD_TOGGLE_STEALTH: "TOGGLE_STEALTH",
}


# ==============================================================================
# 3. FLIGHT DYNAMICS & METRIC STEP MAGNITUDES
# ==============================================================================

# Metric step sizes (distances and angles)
STEP_FORWARD_M: float = 1.0             # Horizontal forward step (+1.0m)
STEP_BACKWARD_M: float = -1.0           # Horizontal backward step (-1.0m)
STEP_BACKWARD_MAG_M: float = 1.0        # Backward absolute step magnitude
STEP_LEFT_M: float = -0.5               # Lateral left step (-0.5m)
STEP_LEFT_MAG_M: float = 0.5            # Left absolute step magnitude
STEP_RIGHT_M: float = 0.5               # Lateral right step (+0.5m)
STEP_LATERAL_M: float = 0.5             # Lateral default step magnitude
STEP_CLIMB_M: float = 0.5               # Vertical climb step (+0.5m alt, -0.5m NED Z)
STEP_DESCEND_M: float = -0.5            # Vertical descent step (-0.5m alt, +0.5m NED Z)
STEP_DESCEND_MAG_M: float = 0.5         # Descend absolute step magnitude
STEP_VERTICAL_M: float = 0.5            # Vertical default step magnitude
STEP_YAW_DEG: float = 15.0              # Yaw angle step (+/-15.0 deg)
STEP_YAW_RATE_DEG_S: float = 20.0       # Yaw angular rate (+/-20.0 deg/s)

# Velocity nudge defaults (m/s and rad/s)
DEFAULT_HORIZ_VEL_M_S: float = 1.0      # Horizontal velocity nudge (1.0 m/s)
DEFAULT_VERT_VEL_M_S: float = 0.5       # Vertical velocity nudge (0.5 m/s)
DEFAULT_YAW_RATE_DEG_S: float = 20.0    # Yaw rotation rate (20.0 deg/s)
PULSE_DURATION_S: float = 0.5           # Velocity pulse duration (seconds)

# Body NED velocity components (FRD Frame: Up is -Z)
VELOCITY_CLIMB_Z: float = -0.5          # Up in FRD is negative Z
VELOCITY_DESCEND_Z: float = 0.5         # Down in FRD is positive Z
VELOCITY_FORWARD_X: float = 1.0         # Forward in FRD is positive X
VELOCITY_BACKWARD_X: float = -1.0       # Backward in FRD is negative X
VELOCITY_LEFT_Y: float = -0.5           # Left in FRD is negative Y
VELOCITY_RIGHT_Y: float = 0.5           # Right in FRD is positive Y
VELOCITY_YAW_RATE_RAD_S: float = 0.349066  # 20 deg/s in radians/sec


@dataclass(frozen=True)
class FlightNudgeVector:
    """Represents local body displacement and velocity deltas in FRD / NED convention."""
    dx_m: float = 0.0                   # Forward (+X) / Backward (-X)
    dy_m: float = 0.0                   # Right (+Y) / Left (-Y)
    dz_m: float = 0.0                   # Down (+Z) / Up (-Z)
    vx_m_s: float = 0.0                 # Forward velocity (m/s)
    vy_m_s: float = 0.0                 # Right velocity (m/s)
    vz_m_s: float = 0.0                 # Down velocity (m/s)
    dyaw_deg: float = 0.0               # Yaw angle delta (deg)
    yaw_rate_deg_s: float = 0.0         # Yaw rate (deg/s)


# Canonical mapping from ActionCode to body NED nudge vector
NUDGE_VECTORS: Dict[int, FlightNudgeVector] = {
    ActionCode.CMD_FORWARD:      FlightNudgeVector(dx_m=1.0, vx_m_s=1.0),
    ActionCode.CMD_BACKWARD:     FlightNudgeVector(dx_m=-1.0, vx_m_s=-1.0),
    ActionCode.CMD_LEFT:         FlightNudgeVector(dy_m=-0.5, vy_m_s=-0.5),
    ActionCode.CMD_RIGHT:        FlightNudgeVector(dy_m=0.5, vy_m_s=0.5),
    ActionCode.CMD_CLIMB:        FlightNudgeVector(dz_m=-0.5, vz_m_s=-0.5),
    ActionCode.CMD_DESCEND:      FlightNudgeVector(dz_m=0.5, vz_m_s=0.5),
    ActionCode.CMD_YAW_LEFT:     FlightNudgeVector(dyaw_deg=-15.0, yaw_rate_deg_s=-20.0),
    ActionCode.CMD_YAW_RIGHT:    FlightNudgeVector(dyaw_deg=15.0, yaw_rate_deg_s=20.0),
    ActionCode.CMD_STOP_HOVER:   FlightNudgeVector(),
}

# Command metadata table: (Name, Description, Default Magnitude)
COMMAND_METADATA: Dict[int, Tuple[str, str, float]] = {
    CMD_FORWARD:        ("FORWARD",        "Move forward (+1.0m)",                   STEP_FORWARD_M),
    CMD_BACKWARD:       ("BACKWARD",       "Move backward (-1.0m)",                  STEP_BACKWARD_MAG_M),
    CMD_LEFT:           ("LEFT",           "Move left (-0.5m)",                      STEP_LATERAL_M),
    CMD_RIGHT:          ("RIGHT",          "Move right (+0.5m)",                     STEP_LATERAL_M),
    CMD_CLIMB:          ("CLIMB",          "Climb altitude (+0.5m)",                 STEP_VERTICAL_M),
    CMD_DESCEND:        ("DESCEND",        "Descend altitude (-0.5m)",               STEP_VERTICAL_M),
    CMD_YAW_LEFT:       ("YAW_LEFT",       "Rotate yaw CCW (-15 deg)",               STEP_YAW_DEG),
    CMD_YAW_RIGHT:      ("YAW_RIGHT",      "Rotate yaw CW (+15 deg)",                STEP_YAW_DEG),
    CMD_STOP_HOVER:     ("STOP_HOVER",     "Active zero-velocity hover brake",       0.0),
    CMD_SKIP_PHASE:     ("SKIP_PHASE",     "Advance autonomous mission phase",       0.0),
    CMD_PAYLOAD_DROP:   ("PAYLOAD_DROP",   "Release payload winch / servo extrude",  1.0),
    CMD_QR_LOCK:        ("QR_LOCK",        "Align / lock reference on QR pattern",   0.0),
    CMD_ARM_DISARM:     ("ARM_DISARM",     "Toggle arm / disarm state",              0.0),
    CMD_LAND:           ("LAND",           "Execute precision landing descent",      0.0),
    CMD_TOGGLE_STEALTH: ("TOGGLE_STEALTH", "Toggle Test Mode vs Stealth Mode",       0.0),
}


# ==============================================================================
# 4. COORDINATE FRAMES & POSITION_TARGET TYPEMASKS
# ==============================================================================

MAV_FRAME_LOCAL_NED: int = 1            # Local coordinate frame, NED
MAV_FRAME_BODY_NED: int = 8             # Body FRD frame (Forward-Right-Down)
MAV_FRAME_BODY_OFFSET_NED: int = 9      # Body offset NED frame

# POSITION_TARGET_TYPEMASK bit definitions (1 = ignore field, 0 = enable field)
TYPEMASK_X_IGNORE: int = 1              # bit 0: ignore position x
TYPEMASK_Y_IGNORE: int = 2              # bit 1: ignore position y
TYPEMASK_Z_IGNORE: int = 4              # bit 2: ignore position z
TYPEMASK_VX_IGNORE: int = 8             # bit 3: ignore velocity x
TYPEMASK_VY_IGNORE: int = 16            # bit 4: ignore velocity y
TYPEMASK_VZ_IGNORE: int = 32            # bit 5: ignore velocity z
TYPEMASK_AX_IGNORE: int = 64            # bit 6: ignore acceleration ax
TYPEMASK_AY_IGNORE: int = 128           # bit 7: ignore acceleration ay
TYPEMASK_AZ_IGNORE: int = 256           # bit 8: ignore acceleration az
TYPEMASK_FORCE_SET: int = 512           # bit 9: is force setpoint
TYPEMASK_YAW_IGNORE: int = 1024         # bit 10: ignore yaw angle
TYPEMASK_YAW_RATE_IGNORE: int = 2048    # bit 11: ignore yaw rate

# Composite Bitmasks for SET_POSITION_TARGET_LOCAL_NED
# MASK_VELOCITY_HOLD (3527 / 0x0DC7):
# 1 + 2 + 4 + 64 + 128 + 256 + 1024 + 2048 = 3527 (vx, vy, vz enabled; x, y, z, ax, ay, az, yaw, yaw_rate ignored)
MASK_VELOCITY_HOLD: int = 3527
VELOCITY_MASK: int = 3527               # ProtocolContract / mock harness alias

# MASK_VELOCITY_WITH_YAW_RATE (1479 / 0x05C7):
# 1 + 2 + 4 + 64 + 128 + 256 + 1024 = 1479 (vx, vy, vz, yaw_rate enabled; x, y, z, ax, ay, az, yaw ignored)
MASK_VELOCITY_WITH_YAW_RATE: int = 1479

# MASK_POSITION_HOLD (4088 / 0x0FF8):
# 8 + 16 + 32 + 64 + 128 + 256 + 512 + 1024 + 2048 = 4088 (x, y, z enabled; velocities & accelerations ignored)
MASK_POSITION_HOLD: int = 4088
POSITION_MASK: int = 4088               # ProtocolContract / mock harness alias


# ==============================================================================
# 5. 16-BIT ROLLING SEQUENCE NUMBER SPECIFICATION
# ==============================================================================

MAX_SEQUENCE_NUM: int = 65535           # 16-bit maximum (0xFFFF)
SEQUENCE_MODULO: int = 65536            # 16-bit modulo (0x10000)
SEQUENCE_HALF_WINDOW: int = 32768       # 16-bit half window (0x8000)


class SequenceCounter:
    """Thread-safe 16-bit rolling sequence counter for MAVLink packet generation."""
    def __init__(self, start: int = 0) -> None:
        self._lock = threading.Lock()
        self._val: int = start & MAX_SEQUENCE_NUM

    def next_seq(self) -> int:
        """Increment and return the next 16-bit sequence number (0..65535)."""
        with self._lock:
            self._val = (self._val + 1) & MAX_SEQUENCE_NUM
            return self._val

    @property
    def current(self) -> int:
        """Return the current sequence number without incrementing."""
        with self._lock:
            return self._val

    def reset(self, val: int = 0) -> None:
        """Reset the sequence counter to a given value."""
        with self._lock:
            self._val = val & MAX_SEQUENCE_NUM


class SequenceDeduplicator:
    """Validates and deduplicates incoming 16-bit sequence packets."""
    def __init__(self, reset_timeout_s: float = 2.0) -> None:
        self._lock = threading.Lock()
        self._last_seq: Optional[int] = None
        self._last_timestamp: float = 0.0
        self._reset_timeout_s: float = reset_timeout_s

    def is_new_packet(self, seq: int, now: Optional[float] = None) -> bool:
        """Determines whether incoming packet sequence represents a fresh command.
        Uses 16-bit circular modular difference: diff = (seq - last_seq) & 0xFFFF.
        """
        if now is None:
            now = time.monotonic()

        with self._lock:
            norm_seq = int(seq) & MAX_SEQUENCE_NUM
            if self._last_seq is None:
                self._last_seq = norm_seq
                self._last_timestamp = now
                return True

            # Handle radio link dropout or extended silence
            if (now - self._last_timestamp) > self._reset_timeout_s:
                self._last_seq = norm_seq
                self._last_timestamp = now
                return True

            diff = (norm_seq - self._last_seq) & MAX_SEQUENCE_NUM
            if diff == 0:
                # Duplicate packet
                return False
            elif diff < SEQUENCE_HALF_WINDOW:
                # Forward packet in active window
                self._last_seq = norm_seq
                self._last_timestamp = now
                return True
            else:
                # Stale / delayed / replay packet
                return False

    @property
    def last_seq(self) -> Optional[int]:
        with self._lock:
            return self._last_seq

    @property
    def last_timestamp(self) -> float:
        with self._lock:
            return self._last_timestamp

    def reset(self) -> None:
        with self._lock:
            self._last_seq = None
            self._last_timestamp = 0.0


# ==============================================================================
# 6. RATE LIMITING & TIMING CONSTANTS
# ==============================================================================

# Rate limiting for laptop hotkey transmitter
KEY_DEBOUNCE_INTERVAL_S: float = 0.20   # 5 Hz cap for held / auto-repeat keys (seconds)
INTER_KEY_GUARD_S: float = 0.05         # 50ms guard gap between alternating keys
STOP_OVERRIDE_DELAY_S: float = 0.0      # Zero-delay override for Emergency Stop / Hover Brake

# Deadman Auto-Hover Safeguard (Strictly < 1.0s)
DEADMAN_TIMEOUT_S: float = 0.8          # Timeout without keypress before auto-hover brake
DEADMAN_POLL_INTERVAL_S: float = 0.05   # 20 Hz watchdog evaluation tick (seconds)

# Heartbeat Rates and Intervals
HEARTBEAT_INTERVAL_S: float = 1.0           # Standard 1 Hz heartbeat interval
GCS_HEARTBEAT_RATE_HZ: float = 1.0          # 1 Hz GCS heartbeat
GCS_HEARTBEAT_INTERVAL_S: float = 1.0       # 1.0s interval
COMPANION_HEARTBEAT_RATE_HZ: float = 1.0    # 1 Hz Companion heartbeat
COMPANION_HEARTBEAT_INTERVAL_S: float = 1.0  # 1.0s interval

# Offboard Setpoint Streaming Cadence
OFFBOARD_STREAM_RATE_HZ: float = 20.0       # 20 Hz setpoint streaming
OFFBOARD_STREAM_INTERVAL_S: float = 0.05    # 0.05s stream tick
OFFBOARD_STREAM_MIN_RATE_HZ: float = 10.0   # 10 Hz minimum
OFFBOARD_STREAM_MAX_RATE_HZ: float = 20.0   # 20 Hz maximum
PX4_OFFBOARD_FAILSAFE_TIMEOUT_S: float = 0.5  # PX4 drops offboard if no setpoint in 500ms


class RateLimiter:
    """Thread-safe rate limiter and debouncer for manual teleoperation commands.

    Enforces:
    - 5 Hz cap (KEY_DEBOUNCE_INTERVAL_S = 0.20s) for held / auto-repeat identical keys.
    - 50ms guard gap (INTER_KEY_GUARD_S = 0.05s) between alternating keys.
    - Zero-delay override (STOP_OVERRIDE_DELAY_S = 0.0s) for CMD_STOP_HOVER (9).
    """
    def __init__(
        self,
        debounce_interval_s: float = KEY_DEBOUNCE_INTERVAL_S,
        guard_interval_s: float = INTER_KEY_GUARD_S,
        stop_override_delay_s: float = STOP_OVERRIDE_DELAY_S,
    ) -> None:
        self.debounce_interval_s: float = debounce_interval_s
        self.guard_interval_s: float = guard_interval_s
        self.stop_override_delay_s: float = stop_override_delay_s
        self.last_send: float = 0.0
        self.last_cmd: Optional[int] = None
        self._lock = threading.Lock()

    def allow(self, cmd: int, now: Optional[float] = None) -> bool:
        """Determines whether a command should be transmitted.

        Args:
            cmd: Command Action ID.
            now: Monotonic timestamp (seconds). If None, uses time.monotonic().

        Returns:
            True if transmission is permitted, False if throttled.
        """
        if now is None:
            now = time.monotonic()

        with self._lock:
            # Emergency Stop / Hover Brake always overrides with zero delay
            if cmd == CMD_STOP_HOVER:
                if self.stop_override_delay_s > 0.0:
                    dt = now - self.last_send
                    if dt < self.stop_override_delay_s:
                        return False
                self.last_send = now
                self.last_cmd = cmd
                return True

            dt = now - self.last_send

            # Held key auto-repeat debounce
            if self.last_cmd is not None and cmd == self.last_cmd:
                if dt < (self.debounce_interval_s - 1e-5):
                    return False

            # Inter-key guard for alternating keys
            if self.last_cmd is not None and cmd != self.last_cmd:
                if dt < (self.guard_interval_s - 1e-5):
                    return False

            self.last_send = now
            self.last_cmd = cmd
            return True

    def reset(self) -> None:
        """Reset rate limiter state."""
        with self._lock:
            self.last_send = 0.0
            self.last_cmd = None


# ==============================================================================
# 7. 3-TIER NUMLOCK-INVARIANT KEY RESOLUTION TABLES
# ==============================================================================

# Tier 1: X11 Keypad keysyms with NumLock ON (0xFFB0 - 0xFFB9)
XK_KP_0: int = 0xFFB0
XK_KP_1: int = 0xFFB1
XK_KP_2: int = 0xFFB2
XK_KP_3: int = 0xFFB3
XK_KP_4: int = 0xFFB4
XK_KP_5: int = 0xFFB5
XK_KP_6: int = 0xFFB6
XK_KP_7: int = 0xFFB7
XK_KP_8: int = 0xFFB8
XK_KP_9: int = 0xFFB9
XK_KP_MULTIPLY: int = 0xFFAA
XK_KP_ADD: int = 0xFFAB
XK_KP_SEPARATOR: int = 0xFFAC
XK_KP_SUBTRACT: int = 0xFFAD
XK_KP_DECIMAL: int = 0xFFAE
XK_KP_DIVIDE: int = 0xFFAF
XK_KP_ENTER: int = 0xFF8D

# Tier 1: X11 Keypad keysyms with NumLock OFF (0xFF95 - 0xFF9F)
XK_KP_HOME: int = 0xFF95    # NumPad 7 without NumLock
XK_KP_LEFT: int = 0xFF96    # NumPad 4 without NumLock
XK_KP_UP: int = 0xFF97      # NumPad 8 without NumLock
XK_KP_RIGHT: int = 0xFF98   # NumPad 6 without NumLock
XK_KP_DOWN: int = 0xFF99    # NumPad 2 without NumLock
XK_KP_PRIOR: int = 0xFF9A   # NumPad 9 / PageUp without NumLock
XK_KP_NEXT: int = 0xFF9B    # NumPad 3 / PageDown without NumLock
XK_KP_END: int = 0xFF9C     # NumPad 1 without NumLock
XK_KP_BEGIN: int = 0xFF9D   # NumPad 5 without NumLock
XK_KP_INSERT: int = 0xFF9E  # NumPad 0 without NumLock
XK_KP_DELETE: int = 0xFF9F  # NumPad . without NumLock

# Tier 1: Windows & Evdev Virtual Keycodes (96 - 111)
VK_NUMPAD0: int = 96
VK_NUMPAD1: int = 97
VK_NUMPAD2: int = 98
VK_NUMPAD3: int = 99
VK_NUMPAD4: int = 100
VK_NUMPAD5: int = 101
VK_NUMPAD6: int = 102
VK_NUMPAD7: int = 103
VK_NUMPAD8: int = 104
VK_NUMPAD9: int = 105
VK_MULTIPLY: int = 106
VK_ADD: int = 107
VK_SEPARATOR: int = 108
VK_SUBTRACT: int = 109
VK_DECIMAL: int = 110
VK_DIVIDE: int = 111

# Tier 1 Table: Virtual Keycodes & X11 Keysyms -> ActionCode
KEY_MAP_TIER1_VIRTUAL: Dict[int, int] = {
    # Forward: Num 8
    XK_KP_8: CMD_FORWARD, XK_KP_UP: CMD_FORWARD, VK_NUMPAD8: CMD_FORWARD,
    # Backward: Num 2
    XK_KP_2: CMD_BACKWARD, XK_KP_DOWN: CMD_BACKWARD, VK_NUMPAD2: CMD_BACKWARD,
    # Left: Num 4
    XK_KP_4: CMD_LEFT, XK_KP_LEFT: CMD_LEFT, VK_NUMPAD4: CMD_LEFT,
    # Right: Num 6
    XK_KP_6: CMD_RIGHT, XK_KP_RIGHT: CMD_RIGHT, VK_NUMPAD6: CMD_RIGHT,
    # Climb: Num 9, Add (+)
    XK_KP_9: CMD_CLIMB, XK_KP_PRIOR: CMD_CLIMB, VK_NUMPAD9: CMD_CLIMB,
    XK_KP_ADD: CMD_CLIMB, VK_ADD: CMD_CLIMB,
    # Descend: Num 7, Subtract (-)
    XK_KP_7: CMD_DESCEND, XK_KP_HOME: CMD_DESCEND, VK_NUMPAD7: CMD_DESCEND,
    XK_KP_SUBTRACT: CMD_DESCEND, VK_SUBTRACT: CMD_DESCEND,
    # Yaw Left: Num 1
    XK_KP_1: CMD_YAW_LEFT, XK_KP_END: CMD_YAW_LEFT, VK_NUMPAD1: CMD_YAW_LEFT,
    # Yaw Right: Num 3 (default aviation mapping)
    XK_KP_3: CMD_YAW_RIGHT, XK_KP_NEXT: CMD_YAW_RIGHT, VK_NUMPAD3: CMD_YAW_RIGHT,
    # Emergency Stop: Num 5, Enter
    XK_KP_5: CMD_STOP_HOVER, XK_KP_BEGIN: CMD_STOP_HOVER, VK_NUMPAD5: CMD_STOP_HOVER,
    XK_KP_ENTER: CMD_STOP_HOVER,
    # Dedicated Stealth Hotkey: Divide (/)
    XK_KP_DIVIDE: CMD_TOGGLE_STEALTH, VK_DIVIDE: CMD_TOGGLE_STEALTH,
    # QR Lock: Decimal (.)
    XK_KP_DECIMAL: CMD_QR_LOCK, XK_KP_DELETE: CMD_QR_LOCK, VK_DECIMAL: CMD_QR_LOCK,
    # Payload Drop: Num 0
    XK_KP_0: CMD_PAYLOAD_DROP, XK_KP_INSERT: CMD_PAYLOAD_DROP, VK_NUMPAD0: CMD_PAYLOAD_DROP,
    # Auxiliary Land: Multiply (*)
    XK_KP_MULTIPLY: CMD_LAND, VK_MULTIPLY: CMD_LAND,
}

# Tier 2 Table: Named Keys (Function Keys, Navigation, Modifiers)
KEY_MAP_TIER2_NAMED: Dict[str, int] = {
    # Yaw
    "f1": CMD_YAW_LEFT,
    "f2": CMD_YAW_RIGHT,
    # Vertical
    "f3": CMD_CLIMB,
    "f4": CMD_DESCEND,
    "page_up": CMD_CLIMB,
    "pageup": CMD_CLIMB,
    "page_down": CMD_DESCEND,
    "pagedown": CMD_DESCEND,
    # Stealth
    "f5": CMD_TOGGLE_STEALTH,
    "kp_divide": CMD_TOGGLE_STEALTH,
    # Planar Horizontal
    "f9": CMD_FORWARD,
    "f10": CMD_BACKWARD,
    "f11": CMD_LEFT,             # Shift+F11 dynamically resolves to CMD_RIGHT
    # Mission Auxiliary
    "f6": CMD_LAND,
    "f7": CMD_QR_LOCK,
    "f8": CMD_SKIP_PHASE,
    "f12": CMD_PAYLOAD_DROP,
    # Emergency Stop / Hover Brake
    "space": CMD_STOP_HOVER,
    "pause": CMD_STOP_HOVER,
    "enter": CMD_STOP_HOVER,
    "return": CMD_STOP_HOVER,
    "begin": CMD_STOP_HOVER,
}

# Tier 3 Table: Character ASCII Fallbacks
KEY_MAP_TIER3_CHAR: Dict[str, int] = {
    "8": CMD_FORWARD,
    "2": CMD_BACKWARD,
    "4": CMD_LEFT,
    "6": CMD_RIGHT,
    "9": CMD_CLIMB,
    "7": CMD_DESCEND,
    "1": CMD_YAW_LEFT,
    "3": CMD_YAW_RIGHT,
    "5": CMD_STOP_HOVER,
    " ": CMD_STOP_HOVER,
    "\r": CMD_STOP_HOVER,
    "\n": CMD_STOP_HOVER,
    "/": CMD_TOGGLE_STEALTH,
    "`": CMD_TOGGLE_STEALTH,
    "~": CMD_TOGGLE_STEALTH,
    "+": CMD_CLIMB,
    "-": CMD_DESCEND,
    "0": CMD_PAYLOAD_DROP,
    ".": CMD_QR_LOCK,
    "*": CMD_LAND,
}


def resolve_key_event(
    key: Any,
    shift_pressed: bool = False,
    layout_mode: str = "aviation",
) -> Optional[int]:
    """3-Tier NumLock-invariant key event resolver.

    Resolution Priority:
    1. Special Modifiers: Shift+F11 -> CMD_RIGHT.
    2. Tier 1: Virtual Keycode / X11 Keysym (integer vk).
    3. Tier 2: Named Keys (string name: f1..f12, space, pause, enter, page_up, page_down, etc.).
    4. Tier 3: ASCII Character Fallbacks (char: '0'..'9', ' ', '/', '`', '~', '+', '-', '.', '*').

    Args:
        key: Key object (pynput Key/KeyCode, integer keysym/VK, or string).
        shift_pressed: True if Shift modifier is active.
        layout_mode: 'aviation' (Num 3 = Yaw Right) or 'vertical' (Num 3 = Descend).

    Returns:
        Canonical command ActionCode (1..15) or None if unmapped.
    """
    if key is None:
        return None

    # Extract potential attributes from pynput or custom mock
    name = getattr(key, "name", None)
    vk = getattr(key, "vk", None)
    char = getattr(key, "char", None)

    # If key is an integer, treat directly as vk
    if isinstance(key, int):
        vk = key

    # If key is a string, check if it's a named key or single character
    if isinstance(key, str):
        if len(key) == 1:
            char = key
        else:
            cleaned = key.strip().replace("'", "").replace('"', "")
            if cleaned.startswith("Key."):
                name = cleaned[4:]
            else:
                name = cleaned

    # Normalize name if present
    name_clean = name.lower() if isinstance(name, str) else None

    # --- Shift Modifier Special Cases ---
    if name_clean == "f11" and shift_pressed:
        return CMD_RIGHT

    # --- Tier 1: Virtual Keycode / X11 Keysym ---
    if vk is not None and isinstance(vk, int):
        if vk in KEY_MAP_TIER1_VIRTUAL:
            cmd = KEY_MAP_TIER1_VIRTUAL[vk]
            # Handle dual layout mode for Num 3 / PageDown
            if layout_mode == "vertical" and vk in (XK_KP_3, XK_KP_NEXT, VK_NUMPAD3):
                return CMD_DESCEND
            return cmd
        # If vk is printable ASCII ord
        if 32 <= vk <= 126:
            c = chr(vk)
            if c in KEY_MAP_TIER3_CHAR:
                cmd = KEY_MAP_TIER3_CHAR[c]
                if layout_mode == "vertical" and c == "3":
                    return CMD_DESCEND
                return cmd

    # --- Tier 2: Named Keys ---
    if name_clean is not None:
        if name_clean in KEY_MAP_TIER2_NAMED:
            return KEY_MAP_TIER2_NAMED[name_clean]
        # Check alias without underscores/dashes (e.g. "pageup", "pagedown")
        alias = name_clean.replace("_", "").replace("-", "")
        if alias in KEY_MAP_TIER2_NAMED:
            return KEY_MAP_TIER2_NAMED[alias]

    # --- Tier 3: ASCII Character Fallback ---
    if char is not None and isinstance(char, str):
        if char in KEY_MAP_TIER3_CHAR:
            cmd = KEY_MAP_TIER3_CHAR[char]
            if layout_mode == "vertical" and char == "3":
                return CMD_DESCEND
            return cmd

    return None


# ==============================================================================
# 8. NETWORK & UDP ENDPOINTS
# ==============================================================================

# QGroundControl MAVLink Forwarding UDP port
DEFAULT_QGC_UDP_PORT: int = 14550
DEFAULT_QGC_FORWARDING_PORT: int = 14550  # Mock harness alias
DEFAULT_QGC_FORWARDING_TARGET: str = f"udpout:127.0.0.1:{DEFAULT_QGC_UDP_PORT}"
DEFAULT_UDP_TARGET: str = DEFAULT_QGC_FORWARDING_TARGET

# Direct Companion UDP test ports (used for standalone/mock tests)
DEFAULT_COMPANION_DIRECT_UDP_PORT: int = 14551
DEFAULT_DIRECT_TEST_PORT: int = 14551    # Mock harness alias
DEFAULT_COMPANION_TEST_LISTEN_TARGET: str = f"udpin:0.0.0.0:{DEFAULT_COMPANION_DIRECT_UDP_PORT}"
DEFAULT_COMPANION_TEST_SEND_TARGET: str = f"udpout:127.0.0.1:{DEFAULT_COMPANION_DIRECT_UDP_PORT}"

# MAVSDK Internal Bridge UDP port (standard PX4 companion port)
DEFAULT_MAVSDK_BRIDGE_UDP_PORT: int = 14540
DEFAULT_COMPANION_PORT: int = 14540      # Mock harness alias
LOCAL_UDP_PORT: int = 14540              # Key_ctrl receiver alias
DEFAULT_MAVSDK_BRIDGE_URL: str = f"udp://:{DEFAULT_MAVSDK_BRIDGE_UDP_PORT}"


# ==============================================================================
# 9. SERIAL PORT SETTINGS & AUTO-DETECTION
# ==============================================================================

# Companion Computer -> Cube Orange USB Serial
DEFAULT_SERIAL_PORT: str = "/dev/ttyACM0"
DEFAULT_SERIAL_BAUD: int = 115200

# Laptop -> Direct Telemetry Radio (SiK / 3DR Radio fallback)
TELEMETRY_RADIO_SERIAL_PORT: str = "/dev/ttyUSB0"
TELEMETRY_RADIO_BAUD: int = 57600

# Ordered glob patterns for automatic flight controller port discovery
SERIAL_AUTODETECT_PATTERNS: Tuple[str, ...] = (
    "/dev/serial/by-id/*CubeOrange*",
    "/dev/serial/by-id/*PX4*",
    "/dev/serial/by-id/*",
    "/dev/ttyACM*",
    "/dev/ttyUSB*",
)


def resolve_serial_port(requested_port: Optional[str] = None, dry_run: bool = False) -> str:
    """Resolve requested serial port or auto-detect available device path.

    Resolution logic:
    1. If requested_port is a network target (e.g. 'udp:', 'tcp:', 'udpout:', 'udpin:'),
       return it directly without filesystem probing.
    2. If requested_port is provided and exists on the filesystem, return it.
    3. In dry-run mode without hardware, return requested_port or DEFAULT_SERIAL_PORT.
    4. Probing: Iterate through SERIAL_AUTODETECT_PATTERNS in defined priority order.
       If matches exist, return the first sorted entry.
    5. Fallback: If no devices match, return requested_port if given, else DEFAULT_SERIAL_PORT.
    """
    if requested_port:
        if requested_port.startswith(("udp:", "tcp:", "udpout:", "udpin:")):
            return requested_port
        if os.path.exists(requested_port):
            return requested_port

    if dry_run:
        return requested_port or DEFAULT_SERIAL_PORT

    for pattern in SERIAL_AUTODETECT_PATTERNS:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]

    return requested_port or DEFAULT_SERIAL_PORT


# ==============================================================================
# 10. DYNAMIC LOGGING & STEALTH CONTROL
# ==============================================================================

# MAVLink Severity for QGC Status Logging
# STRICT REQUIREMENT: Only MAV_SEVERITY_INFO (6) is allowed for test mode logs.
# Severities <= 4 (Emergency, Alert, Critical, Error, Warning) and 5 (Notice)
# are strictly prohibited to prevent QGC HUD popup banners and audio alerts.
MAV_SEVERITY_INFO: int = 6

# Maximum payload length for MAVLink STATUSTEXT message
STATUSTEXT_MAX_LEN: int = 50
MAX_STATUSTEXT_LEN: int = 50            # Mock harness alias

# Stealth Mode State Defaults
DEFAULT_STEALTH_MODE: bool = False      # Default is Test Mode (verbose QGC logging)

# Command parameter values for dynamic stealth toggle (COMMAND_LONG #31010 param2)
STEALTH_FLAG_ON: float = 1.0            # Force Stealth Mode ON (silence STATUSTEXT)
STEALTH_FLAG_OFF: float = 0.0           # Force Test Mode ON (enable STATUSTEXT)
STEALTH_FLAG_TOGGLE: float = -1.0       # Invert current stealth state

# QGC Status Message Format Templates
STATUSTEXT_RX_TEMPLATE: str = "[RPi5 RX] Cmd: {name} (id={action_id})"
STATUSTEXT_EXEC_TEMPLATE: str = "[RPi5->Cube] Executed: {name} ({details})"


def format_statustext(message: str) -> bytes:
    """Format and clamp string to strictly <= 50 bytes null-terminated UTF-8
    for MAVLink STATUSTEXT message transmission.
    """
    if not isinstance(message, str):
        message = str(message)
    encoded = message.encode("utf-8", errors="replace")
    if len(encoded) > STATUSTEXT_MAX_LEN:
        encoded = encoded[:STATUSTEXT_MAX_LEN]
    return encoded


def is_severity_allowed(severity: int) -> bool:
    """Validate that severity complies with the Test Mode contract.
    Returns True only for MAV_SEVERITY_INFO (6).
    Rejects any severity <= 4 or non-info severities.
    """
    return severity == MAV_SEVERITY_INFO
