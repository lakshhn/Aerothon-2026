# manual_rpi/tests/mock_harness.py
"""
Mock Test Harness for Manual Drone Teleoperation System (manual_rpi).
======================================================================
Provides MockPX4 (Cube Orange flight controller simulation),
MockQGC (QGroundControl telemetry listener simulation),
VirtualPTYBridge (serial PTY emulation), and Canonical Protocol Contracts.
"""

from __future__ import annotations

import os
import pty
import select
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

# Enforce MAVLink 2.0
os.environ["MAVLINK20"] = "1"

from pymavlink.dialects.v20 import common as mavlink2


# ==============================================================================
# CANONICAL PROTOCOL CONTRACT SPECIFICATIONS
# ==============================================================================
class ProtocolContract:
    """Canonical constants matching PROJECT.md and ORIGINAL_REQUEST.md exactly."""

    # MAVLink Protocol IDs
    MAVLINK_VERSION = 2
    MAV_CMD_USER_1 = 31010
    MAV_CMD_DO_SET_MODE = 176
    PX4_CUSTOM_MODE_OFFBOARD = 6

    TARGET_SYSTEM_ID = 1          # Cube Orange
    TARGET_COMPONENT_ID = 191     # RPi5 Companion Computer
    SENDER_SYSID = 255            # Laptop GCS System ID
    SENDER_COMPID = 190           # Laptop GCS Teleop Component ID
    CUBE_SYSID = 1                # Cube Orange Flight Controller
    CUBE_COMPID = 1               # Main Autopilot Component ID
    RPI5_SYSID = 1                # Companion Computer System ID
    RPI5_COMPID = 191             # Companion Computer Component ID

    # Action Codes
    CMD_FORWARD = 1
    CMD_BACKWARD = 2
    CMD_LEFT = 3
    CMD_RIGHT = 4
    CMD_CLIMB = 5
    CMD_DESCEND = 6
    CMD_YAW_LEFT = 7
    CMD_YAW_RIGHT = 8
    CMD_STOP_HOVER = 9
    CMD_SKIP_PHASE = 10
    CMD_PAYLOAD_DROP = 11
    CMD_QR_LOCK = 12
    CMD_TOGGLE_STEALTH = 15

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
        CMD_TOGGLE_STEALTH: "TOGGLE_STEALTH",
    }

    # Step Magnitudes
    STEP_CLIMB_M = 0.5
    STEP_DESCEND_M = -0.5
    STEP_FORWARD_M = 1.0
    STEP_BACKWARD_M = -1.0
    STEP_LEFT_M = -0.5
    STEP_RIGHT_M = 0.5
    STEP_YAW_DEG = 15.0
    STEP_YAW_RATE_DEG_S = 20.0

    # Body NED Velocity Representations (FRD Frame: Up is -Z)
    VELOCITY_CLIMB_Z = -0.5       # Negative down = climb
    VELOCITY_DESCEND_Z = 0.5      # Positive down = descend
    VELOCITY_FORWARD_X = 1.0
    VELOCITY_BACKWARD_X = -1.0
    VELOCITY_LEFT_Y = -0.5
    VELOCITY_RIGHT_Y = 0.5
    VELOCITY_YAW_RATE_RAD_S = 0.349066  # ~20 deg/s

    # Coordinate Frames and Bitmasks
    MAV_FRAME_BODY_NED = mavlink2.MAV_FRAME_BODY_NED  # 8
    VELOCITY_MASK = 3527          # 0b0000_1111_1100_0111 (vx, vy, vz, yaw_rate enabled)
    POSITION_MASK = 4088          # 0b0000_1111_1111_1000 (x, y, z enabled)

    # Timing Constants
    KEY_DEBOUNCE_INTERVAL_S = 0.20   # 5 Hz max rate
    INTER_KEY_GUARD_S = 0.05        # 50 ms inter-command gap
    STOP_OVERRIDE_DELAY_S = 0.0     # Immediate stop
    DEADMAN_TIMEOUT_S = 0.8         # Watchdog auto-hover timeout (strictly < 1.0s)
    OFFBOARD_STREAM_RATE_HZ = 20    # 20 Hz setpoint streaming
    OFFBOARD_STREAM_INTERVAL_S = 0.05
    GCS_HEARTBEAT_RATE_HZ = 1.0
    COMPANION_HEARTBEAT_RATE_HZ = 1.0

    # Logging Constants
    MAV_SEVERITY_INFO = mavlink2.MAV_SEVERITY_INFO  # 6
    MAX_STATUSTEXT_LEN = 50

    # Networking Defaults
    DEFAULT_QGC_FORWARDING_PORT = 14550
    DEFAULT_DIRECT_TEST_PORT = 14551
    DEFAULT_COMPANION_PORT = 14540
    DEFAULT_SERIAL_BAUD = 115200


# ==============================================================================
# KEY RESOLVER SPECIFICATION (3-TIER NUMLOCK INVARIANT)
# ==============================================================================
class KeyResolverSpec:
    """Simulates and verifies 3-tier NumLock-invariant key resolution."""

    # Tier 1: Virtual Keycodes & X11 Keysyms
    # Keysyms: 0xFFB0-0xFFB9 (KP_0..KP_9), 0xFF95-0xFF9D (KP_Home, KP_Up, etc.)
    # Windows/Evdev VKs: 96-105 (VK_NUMPAD0..VK_NUMPAD9)
    KEYSYM_MAP: Dict[int, int] = {
        0xFFB9: ProtocolContract.CMD_CLIMB,       # KP_9 (NumLock ON)
        0xFF9A: ProtocolContract.CMD_CLIMB,       # KP_Prior / 9 (NumLock OFF)
        105: ProtocolContract.CMD_CLIMB,          # VK_NUMPAD9
        0xFFB7: ProtocolContract.CMD_DESCEND,     # KP_7 (NumLock ON)
        0xFF95: ProtocolContract.CMD_DESCEND,     # KP_Home / 7 (NumLock OFF)
        103: ProtocolContract.CMD_DESCEND,        # VK_NUMPAD7
        0xFFB8: ProtocolContract.CMD_FORWARD,     # KP_8 (NumLock ON)
        0xFF97: ProtocolContract.CMD_FORWARD,     # KP_Up / 8 (NumLock OFF)
        104: ProtocolContract.CMD_FORWARD,        # VK_NUMPAD8
        0xFFB2: ProtocolContract.CMD_BACKWARD,    # KP_2 (NumLock ON)
        0xFF99: ProtocolContract.CMD_BACKWARD,    # KP_Down / 2 (NumLock OFF)
        98: ProtocolContract.CMD_BACKWARD,         # VK_NUMPAD2
        0xFFB4: ProtocolContract.CMD_LEFT,        # KP_4 (NumLock ON)
        0xFF96: ProtocolContract.CMD_LEFT,        # KP_Left / 4 (NumLock OFF)
        100: ProtocolContract.CMD_LEFT,           # VK_NUMPAD4
        0xFFB6: ProtocolContract.CMD_RIGHT,       # KP_6 (NumLock ON)
        0xFF98: ProtocolContract.CMD_RIGHT,       # KP_Right / 6 (NumLock OFF)
        102: ProtocolContract.CMD_RIGHT,          # VK_NUMPAD6
        0xFFB1: ProtocolContract.CMD_YAW_LEFT,    # KP_1 (NumLock ON)
        0xFF9C: ProtocolContract.CMD_YAW_LEFT,    # KP_End / 1 (NumLock OFF)
        97: ProtocolContract.CMD_YAW_LEFT,        # VK_NUMPAD1
        0xFFB3: ProtocolContract.CMD_YAW_RIGHT,   # KP_3 (NumLock ON)
        0xFF9B: ProtocolContract.CMD_YAW_RIGHT,   # KP_Next / 3 (NumLock OFF)
        99: ProtocolContract.CMD_YAW_RIGHT,       # VK_NUMPAD3
        0xFFB5: ProtocolContract.CMD_STOP_HOVER,  # KP_5 (NumLock ON)
        0xFF9D: ProtocolContract.CMD_STOP_HOVER,  # KP_Begin / 5 (NumLock OFF)
        101: ProtocolContract.CMD_STOP_HOVER,     # VK_NUMPAD5
        0xFF8D: ProtocolContract.CMD_STOP_HOVER,  # KP_Enter
        0xFFAF: ProtocolContract.CMD_TOGGLE_STEALTH, # KP_Divide ('/')
        111: ProtocolContract.CMD_TOGGLE_STEALTH,    # VK_DIVIDE
        0xFF9E: ProtocolContract.CMD_PAYLOAD_DROP,   # KP_Insert / 0 (NumLock OFF)
    }

    # Tier 2: Named Keys (Function Keys, Navigation, Modifiers)
    NAMED_KEY_MAP: Dict[str, int] = {
        "F1": ProtocolContract.CMD_YAW_LEFT,
        "F2": ProtocolContract.CMD_YAW_RIGHT,
        "F3": ProtocolContract.CMD_CLIMB,
        "PageUp": ProtocolContract.CMD_CLIMB,
        "Page_Up": ProtocolContract.CMD_CLIMB,
        "F4": ProtocolContract.CMD_DESCEND,
        "PageDown": ProtocolContract.CMD_DESCEND,
        "Page_Down": ProtocolContract.CMD_DESCEND,
        "F5": ProtocolContract.CMD_TOGGLE_STEALTH,
        "F8": ProtocolContract.CMD_SKIP_PHASE,
        "F9": ProtocolContract.CMD_FORWARD,
        "F10": ProtocolContract.CMD_BACKWARD,
        "F11": ProtocolContract.CMD_LEFT,
        "F12": ProtocolContract.CMD_PAYLOAD_DROP,
        "Space": ProtocolContract.CMD_STOP_HOVER,
        "space": ProtocolContract.CMD_STOP_HOVER,
        "Pause": ProtocolContract.CMD_STOP_HOVER,
        "Return": ProtocolContract.CMD_STOP_HOVER,
    }

    # Tier 3: Character ASCII Fallbacks
    CHAR_MAP: Dict[str, int] = {
        "9": ProtocolContract.CMD_CLIMB,
        "7": ProtocolContract.CMD_DESCEND,
        "8": ProtocolContract.CMD_FORWARD,
        "2": ProtocolContract.CMD_BACKWARD,
        "4": ProtocolContract.CMD_LEFT,
        "6": ProtocolContract.CMD_RIGHT,
        "1": ProtocolContract.CMD_YAW_LEFT,
        "3": ProtocolContract.CMD_YAW_RIGHT,
        "5": ProtocolContract.CMD_STOP_HOVER,
        "`": ProtocolContract.CMD_TOGGLE_STEALTH,
        "/": ProtocolContract.CMD_TOGGLE_STEALTH,
        " ": ProtocolContract.CMD_STOP_HOVER,
    }

    @classmethod
    def resolve(cls, key: Any, numlock_active: bool = False) -> Optional[int]:
        """Resolves key identifier across the 3 tiers regardless of NumLock."""
        # Check raw space char first
        if key == " " or key == "space" or key == "Space":
            return ProtocolContract.CMD_STOP_HOVER

        # Tier 1: Integer keysym / VK
        if isinstance(key, int):
            if key in cls.KEYSYM_MAP:
                return cls.KEYSYM_MAP[key]
            # Try char conversion if printable ASCII
            if 32 <= key <= 126:
                return cls.CHAR_MAP.get(chr(key))
            return None

        # String representation
        key_str = str(key).strip().replace("'", "").replace('"', '')

        # Check Tier 2: Named keys
        if key_str in cls.NAMED_KEY_MAP:
            return cls.NAMED_KEY_MAP[key_str]

        # Check Key.xxx representations from pynput (e.g. Key.f1, Key.space)
        if key_str.startswith("Key."):
            name = key_str[4:]
            name_upper = name.upper()
            if name_upper in cls.NAMED_KEY_MAP:
                return cls.NAMED_KEY_MAP[name_upper]
            if name in cls.NAMED_KEY_MAP:
                return cls.NAMED_KEY_MAP[name]

        # Check Tier 3: Char map
        if key_str in cls.CHAR_MAP:
            return cls.CHAR_MAP[key_str]

        return None


# ==============================================================================
# DATA MODELS FOR RECORDED TELEMETRY
# ==============================================================================
@dataclass
class RecordedSetpoint:
    timestamp: float
    time_boot_ms: int
    target_system: int
    target_component: int
    coordinate_frame: int
    type_mask: int
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    afx: float
    afy: float
    afz: float
    yaw: float
    yaw_rate: float


@dataclass
class RecordedStatusText:
    timestamp: float
    severity: int
    text: str


@dataclass
class RecordedCommandLong:
    timestamp: float
    target_system: int
    target_component: int
    command: int
    confirmation: int
    param1: float
    param2: float
    param3: float
    param4: float
    param5: float
    param6: float
    param7: float


# ==============================================================================
# MOCK PX4 FLIGHT CONTROLLER (Cube Orange Simulator)
# ==============================================================================
class MockPX4:
    """
    Simulates a PX4 Autopilot on Cube Orange over MAVLink UDP.
    - Emits 1 Hz Heartbeat (sysid=1, compid=1)
    - Emits 10 Hz LOCAL_POSITION_NED
    - Handles MAV_CMD_DO_SET_MODE (mode 6 / Offboard) and responds with COMMAND_ACK
    - Records all SET_POSITION_TARGET_LOCAL_NED setpoints with timestamps
    - Routes / records COMMAND_LONG commands addressed to compid 191
    """

    def __init__(self, bind_ip: str = "127.0.0.1", bind_port: int = 0):
        self.bind_ip = bind_ip
        self.bind_port = bind_port
        self.sock: Optional[socket.socket] = None
        self.actual_port: int = bind_port

        self.mav = mavlink2.MAVLink(None, srcSystem=ProtocolContract.CUBE_SYSID, srcComponent=ProtocolContract.CUBE_COMPID)
        self.running = False
        self._lock = threading.Lock()

        # Telemetry State
        self.custom_mode: int = 0  # 6 = Offboard
        self.is_armed: bool = True
        self.current_x: float = 0.0
        self.current_y: float = 0.0
        self.current_z: float = -10.0 # Flying at 10m altitude
        self.current_vx: float = 0.0
        self.current_vy: float = 0.0
        self.current_vz: float = 0.0

        # Recorded Messages
        self.recorded_setpoints: List[RecordedSetpoint] = []
        self.recorded_commands: List[RecordedCommandLong] = []
        self.routed_companion_packets: List[bytes] = []

        # Peer addresses
        self.client_endpoints: set = set()

        # Threads
        self.rx_thread: Optional[threading.Thread] = None
        self.tx_thread: Optional[threading.Thread] = None

    def start(self) -> int:
        """Starts MockPX4 UDP socket and worker threads. Returns bound port."""
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.bind_ip, self.bind_port))
        self.actual_port = self.sock.getsockname()[1]
        self.sock.settimeout(0.1)

        self.running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, name="MockPX4_RX", daemon=True)
        self.tx_thread = threading.Thread(target=self._tx_loop, name="MockPX4_TX", daemon=True)
        self.rx_thread.start()
        self.tx_thread.start()
        return self.actual_port

    def stop(self) -> None:
        """Stops MockPX4 cleanly."""
        self.running = False
        if self.rx_thread and self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)
        if self.tx_thread and self.tx_thread.is_alive():
            self.tx_thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _rx_loop(self) -> None:
        parser = mavlink2.MAVLink(None)
        while self.running and self.sock:
            try:
                data, addr = self.sock.recvfrom(4096)
                with self._lock:
                    self.client_endpoints.add(addr)

                msgs = parser.parse_buffer(data)
                if not msgs:
                    continue

                for msg in msgs:
                    msg_type = msg.get_type()
                    t_now = time.monotonic()

                    if msg_type == "COMMAND_LONG":
                        rec_cmd = RecordedCommandLong(
                            timestamp=t_now,
                            target_system=msg.target_system,
                            target_component=msg.target_component,
                            command=msg.command,
                            confirmation=msg.confirmation,
                            param1=float(msg.param1),
                            param2=float(msg.param2),
                            param3=float(msg.param3),
                            param4=float(msg.param4),
                            param5=float(msg.param5),
                            param6=float(msg.param6),
                            param7=float(msg.param7),
                        )
                        with self._lock:
                            self.recorded_commands.append(rec_cmd)

                        # Handle DO_SET_MODE
                        if msg.command == ProtocolContract.MAV_CMD_DO_SET_MODE:
                            with self._lock:
                                self.custom_mode = int(msg.param2)
                            ack = self.mav.command_ack_encode(
                                command=msg.command,
                                result=mavlink2.MAV_RESULT_ACCEPTED
                            )
                            self._send_raw(ack.pack(self.mav), addr)

                        # Simulate internal router: Route packets destined for RPi5
                        if msg.target_component == ProtocolContract.TARGET_COMPONENT_ID:
                            with self._lock:
                                self.routed_companion_packets.append(data)

                    elif msg_type == "SET_POSITION_TARGET_LOCAL_NED":
                        rec_sp = RecordedSetpoint(
                            timestamp=t_now,
                            time_boot_ms=msg.time_boot_ms,
                            target_system=msg.target_system,
                            target_component=msg.target_component,
                            coordinate_frame=msg.coordinate_frame,
                            type_mask=msg.type_mask,
                            x=msg.x, y=msg.y, z=msg.z,
                            vx=msg.vx, vy=msg.vy, vz=msg.vz,
                            afx=msg.afx, afy=msg.afy, afz=msg.afz,
                            yaw=msg.yaw, yaw_rate=msg.yaw_rate
                        )
                        with self._lock:
                            self.recorded_setpoints.append(rec_sp)
                            # Update simulated telemetry state
                            self.current_vx = msg.vx
                            self.current_vy = msg.vy
                            self.current_vz = msg.vz

            except socket.timeout:
                continue
            except Exception:
                if not self.running:
                    break

    def _tx_loop(self) -> None:
        last_hb = 0.0
        last_pos = 0.0
        while self.running and self.sock:
            now = time.monotonic()
            # 1 Hz Heartbeat
            if now - last_hb >= 1.0:
                last_hb = now
                with self._lock:
                    base_mode = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    if self.is_armed:
                        base_mode |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
                    custom_mode = self.custom_mode

                hb = self.mav.heartbeat_encode(
                    type=mavlink2.MAV_TYPE_QUADROTOR,
                    autopilot=mavlink2.MAV_AUTOPILOT_PX4,
                    base_mode=base_mode,
                    custom_mode=custom_mode,
                    system_status=mavlink2.MAV_STATE_ACTIVE
                )
                self._broadcast(hb.pack(self.mav))

            # 10 Hz LOCAL_POSITION_NED
            if now - last_pos >= 0.10:
                last_pos = now
                with self._lock:
                    x, y, z = self.current_x, self.current_y, self.current_z
                    vx, vy, vz = self.current_vx, self.current_vy, self.current_vz

                pos = self.mav.local_position_ned_encode(
                    time_boot_ms=int(now * 1000) & 0xFFFFFFFF,
                    x=x, y=y, z=z,
                    vx=vx, vy=vy, vz=vz
                )
                self._broadcast(pos.pack(self.mav))

            time.sleep(0.01)

    def _send_raw(self, payload: bytes, addr: Tuple[str, int]) -> None:
        if self.sock and self.running:
            try:
                self.sock.sendto(payload, addr)
            except Exception:
                pass

    def _broadcast(self, payload: bytes) -> None:
        with self._lock:
            endpoints = list(self.client_endpoints)
        for ep in endpoints:
            self._send_raw(payload, ep)

    # --- Query Methods ---
    def get_setpoints(self) -> List[RecordedSetpoint]:
        with self._lock:
            return list(self.recorded_setpoints)

    def get_last_setpoint(self) -> Optional[RecordedSetpoint]:
        with self._lock:
            return self.recorded_setpoints[-1] if self.recorded_setpoints else None

    def clear_setpoints(self) -> None:
        with self._lock:
            self.recorded_setpoints.clear()

    def get_commands(self) -> List[RecordedCommandLong]:
        with self._lock:
            return list(self.recorded_commands)

    def clear_commands(self) -> None:
        with self._lock:
            self.recorded_commands.clear()

    def wait_for_setpoints(self, min_count: int = 1, timeout: float = 2.0) -> List[RecordedSetpoint]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if len(self.recorded_setpoints) >= min_count:
                    return list(self.recorded_setpoints)
            time.sleep(0.02)
        with self._lock:
            return list(self.recorded_setpoints)


# ==============================================================================
# MOCK QGC LISTENER (Ground Control Station Simulator)
# ==============================================================================
class MockQGC:
    """
    Simulates QGroundControl listening on UDP 14550.
    - Emits 1 Hz GCS Heartbeat (sysid=255, compid=190)
    - Records all STATUSTEXT messages
    - Audits severity levels (Test Mode must be MAV_SEVERITY_INFO == 6)
    - Audits stealth mode (0 STATUSTEXT messages received)
    """

    def __init__(self, bind_ip: str = "127.0.0.1", bind_port: int = 0):
        self.bind_ip = bind_ip
        self.bind_port = bind_port
        self.sock: Optional[socket.socket] = None
        self.actual_port: int = bind_port

        self.mav = mavlink2.MAVLink(None, srcSystem=ProtocolContract.SENDER_SYSID, srcComponent=ProtocolContract.SENDER_COMPID)
        self.running = False
        self._lock = threading.Lock()

        self.recorded_statustexts: List[RecordedStatusText] = []
        self.target_peers: set = set()

        self.rx_thread: Optional[threading.Thread] = None
        self.tx_thread: Optional[threading.Thread] = None

    def start(self) -> int:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.bind_ip, self.bind_port))
        self.actual_port = self.sock.getsockname()[1]
        self.sock.settimeout(0.1)

        self.running = True
        self.rx_thread = threading.Thread(target=self._rx_loop, name="MockQGC_RX", daemon=True)
        self.tx_thread = threading.Thread(target=self._tx_loop, name="MockQGC_TX", daemon=True)
        self.rx_thread.start()
        self.tx_thread.start()
        return self.actual_port

    def stop(self) -> None:
        self.running = False
        if self.rx_thread and self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)
        if self.tx_thread and self.tx_thread.is_alive():
            self.tx_thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _rx_loop(self) -> None:
        parser = mavlink2.MAVLink(None)
        while self.running and self.sock:
            try:
                data, addr = self.sock.recvfrom(4096)
                with self._lock:
                    self.target_peers.add(addr)

                msgs = parser.parse_buffer(data)
                if not msgs:
                    continue

                for msg in msgs:
                    if msg.get_type() == "STATUSTEXT":
                        raw_text = msg.text
                        if isinstance(raw_text, bytes):
                            text_str = raw_text.decode("utf-8", errors="replace").rstrip("\x00")
                        else:
                            text_str = str(raw_text).rstrip("\x00")

                        rec = RecordedStatusText(
                            timestamp=time.monotonic(),
                            severity=msg.severity,
                            text=text_str
                        )
                        with self._lock:
                            self.recorded_statustexts.append(rec)

            except socket.timeout:
                continue
            except Exception:
                if not self.running:
                    break

    def _tx_loop(self) -> None:
        last_hb = 0.0
        while self.running and self.sock:
            now = time.monotonic()
            if now - last_hb >= 1.0:
                last_hb = now
                hb = self.mav.heartbeat_encode(
                    type=mavlink2.MAV_TYPE_GCS,
                    autopilot=mavlink2.MAV_AUTOPILOT_INVALID,
                    base_mode=0,
                    custom_mode=0,
                    system_status=mavlink2.MAV_STATE_ACTIVE
                )
                payload = hb.pack(self.mav)
                with self._lock:
                    peers = list(self.target_peers)
                for p in peers:
                    try:
                        self.sock.sendto(payload, p)
                    except Exception:
                        pass
            time.sleep(0.05)

    def send_teleop_command(
        self,
        action_id: int,
        param2: float = 0.0,
        seq: int = 1,
        target_ip: str = "127.0.0.1",
        target_port: int = 14550
    ) -> None:
        """Sends MAV_CMD_USER_1 (31010) COMMAND_LONG as a teleop sender would."""
        cmd = self.mav.command_long_encode(
            target_system=ProtocolContract.TARGET_SYSTEM_ID,
            target_component=ProtocolContract.TARGET_COMPONENT_ID,
            command=ProtocolContract.MAV_CMD_USER_1,
            confirmation=0,
            param1=float(action_id),
            param2=float(param2),
            param3=0.0,
            param4=0.0,
            param5=0.0,
            param6=0.0,
            param7=float(seq)
        )
        payload = cmd.pack(self.mav)
        if self.sock:
            self.sock.sendto(payload, (target_ip, target_port))

    # --- Query & Assertion Methods ---
    def get_statustexts(self) -> List[RecordedStatusText]:
        with self._lock:
            return list(self.recorded_statustexts)

    def clear_statustexts(self) -> None:
        with self._lock:
            self.recorded_statustexts.clear()

    def wait_for_statustexts(self, min_count: int = 1, timeout: float = 2.0) -> List[RecordedStatusText]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if len(self.recorded_statustexts) >= min_count:
                    return list(self.recorded_statustexts)
            time.sleep(0.02)
        with self._lock:
            return list(self.recorded_statustexts)

    def assert_no_popups(self) -> None:
        """Asserts no STATUSTEXT has severity <= 4 (Emergency, Alert, Critical, Error, Warning)."""
        with self._lock:
            for st in self.recorded_statustexts:
                assert st.severity > 4, (
                    f"HUD Warning/Error popup detected: severity {st.severity} ('{st.text}')"
                )

    def assert_all_info(self) -> None:
        """Asserts all received STATUSTEXT messages have severity == 6 (MAV_SEVERITY_INFO)."""
        with self._lock:
            assert len(self.recorded_statustexts) > 0, "No STATUSTEXT messages received"
            for st in self.recorded_statustexts:
                assert st.severity == ProtocolContract.MAV_SEVERITY_INFO, (
                    f"Expected severity 6 (INFO), got {st.severity}: '{st.text}'"
                )

    def assert_silence(self) -> None:
        """Asserts that 0 STATUSTEXT messages were emitted (Stealth mode guarantee)."""
        with self._lock:
            assert len(self.recorded_statustexts) == 0, (
                f"Stealth violation: {len(self.recorded_statustexts)} messages emitted: "
                f"{[s.text for s in self.recorded_statustexts]}"
            )


# ==============================================================================
# VIRTUAL SERIAL PTY BRIDGE
# ==============================================================================
class VirtualPTYBridge:
    """
    Simulates a serial connection (such as /dev/ttyACM0 or /dev/ttyUSB0)
    using a Linux pseudo-terminal pair (pty.openpty()).
    """

    def __init__(self):
        self.master_fd: Optional[int] = None
        self.slave_fd: Optional[int] = None
        self.slave_path: Optional[str] = None
        self.is_open: bool = False

    def open(self) -> str:
        """Opens PTY pair and returns slave path."""
        self.master_fd, self.slave_fd = pty.openpty()
        self.slave_path = os.ttyname(self.slave_fd)
        self.is_open = True
        return self.slave_path

    def write_master(self, data: bytes) -> int:
        """Writes data into master (appears on slave rx)."""
        if not self.is_open or self.master_fd is None:
            raise RuntimeError("PTY bridge is not open")
        return os.write(self.master_fd, data)

    def read_master(self, size: int = 1024, timeout: float = 0.5) -> bytes:
        """Reads data written to slave by companion."""
        if not self.is_open or self.master_fd is None:
            raise RuntimeError("PTY bridge is not open")
        r, _, _ = select.select([self.master_fd], [], [], timeout)
        if r:
            return os.read(self.master_fd, size)
        return b""

    def close(self) -> None:
        """Closes master and slave file descriptors."""
        self.is_open = False
        if self.master_fd is not None:
            try:
                os.close(self.master_fd)
            except Exception:
                pass
            self.master_fd = None
        if self.slave_fd is not None:
            try:
                os.close(self.slave_fd)
            except Exception:
                pass
            self.slave_fd = None
        self.slave_path = None


# ==============================================================================
# MOCK COMPANION EXECUTOR (Reference Pipeline Simulator)
# ==============================================================================
class MockCompanionExecutor:
    """
    Reference simulator for manual_rpi companion computer pipeline.
    Bridges incoming teleop COMMAND_LONG commands to 20 Hz SET_POSITION_TARGET_LOCAL_NED
    setpoints streamed to MockPX4, runs the 0.8s deadman auto-hover watchdog,
    and publishes STATUSTEXT to MockQGC according to stealth state.
    """

    def __init__(
        self,
        px4_target: Tuple[str, int],
        qgc_target: Tuple[str, int],
        stealth_enabled: bool = False
    ):
        self.px4_target = px4_target
        self.qgc_target = qgc_target
        self.stealth_enabled = stealth_enabled

        self.sock: Optional[socket.socket] = None
        self.running = False
        self._lock = threading.Lock()

        self.mav = mavlink2.MAVLink(
            None,
            srcSystem=ProtocolContract.RPI5_SYSID,
            srcComponent=ProtocolContract.RPI5_COMPID
        )

        # Velocity State
        self.current_vx: float = 0.0
        self.current_vy: float = 0.0
        self.current_vz: float = 0.0
        self.current_yaw_rate: float = 0.0
        self.is_deadman_braked: bool = True
        self.last_nudge_time: float = 0.0

        # Offboard Loop Thread
        self.stream_thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running = True
        self.stream_thread = threading.Thread(target=self._stream_loop, name="Companion_Stream", daemon=True)
        self.stream_thread.start()

    def stop(self) -> None:
        self.running = False
        if self.stream_thread and self.stream_thread.is_alive():
            self.stream_thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def process_command(self, action_id: int, param2: float = 0.0) -> None:
        """Processes incoming teleop command according to protocol contracts."""
        t_now = time.monotonic()
        action_name = ProtocolContract.ACTION_NAMES.get(action_id, f"UNKNOWN_{action_id}")

        with self._lock:
            # Handle Stealth Toggle first
            if action_id == ProtocolContract.CMD_TOGGLE_STEALTH:
                self.stealth_enabled = not self.stealth_enabled
                if not self.stealth_enabled:
                    self._emit_statustext("[RPi5] Dynamic mode: TEST MODE (INFO)")
                return

            # Emit RX log if not stealth
            if not self.stealth_enabled:
                self._emit_statustext(f"[RPi5 RX] Cmd: {action_name} (id={action_id})")

            # Handle Actions
            if action_id == ProtocolContract.CMD_CLIMB:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = ProtocolContract.VELOCITY_CLIMB_Z
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_DESCEND:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = ProtocolContract.VELOCITY_DESCEND_Z
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_FORWARD:
                self.current_vx = ProtocolContract.VELOCITY_FORWARD_X
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_BACKWARD:
                self.current_vx = ProtocolContract.VELOCITY_BACKWARD_X
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_LEFT:
                self.current_vx = 0.0
                self.current_vy = ProtocolContract.VELOCITY_LEFT_Y
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_RIGHT:
                self.current_vx = 0.0
                self.current_vy = ProtocolContract.VELOCITY_RIGHT_Y
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_YAW_LEFT:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = -ProtocolContract.VELOCITY_YAW_RATE_RAD_S
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_YAW_RIGHT:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = ProtocolContract.VELOCITY_YAW_RATE_RAD_S
                self.is_deadman_braked = False
                self.last_nudge_time = t_now

            elif action_id == ProtocolContract.CMD_STOP_HOVER:
                self.current_vx = 0.0
                self.current_vy = 0.0
                self.current_vz = 0.0
                self.current_yaw_rate = 0.0
                self.is_deadman_braked = True
                self.last_nudge_time = 0.0

            # Emit execution log if not stealth
            if not self.stealth_enabled:
                self._emit_statustext(f"[RPi5->Cube] Executed: {action_name}")

    def _stream_loop(self) -> None:
        last_hb = 0.0
        while self.running and self.sock:
            t_now = time.monotonic()

            with self._lock:
                # Deadman Watchdog Check (0.8s)
                if not self.is_deadman_braked and (t_now - self.last_nudge_time >= ProtocolContract.DEADMAN_TIMEOUT_S):
                    self.current_vx = 0.0
                    self.current_vy = 0.0
                    self.current_vz = 0.0
                    self.current_yaw_rate = 0.0
                    self.is_deadman_braked = True
                    if not self.stealth_enabled:
                        self._emit_statustext("[RPi5] Deadman brake: Auto-hover engaged")

                vx = self.current_vx
                vy = self.current_vy
                vz = self.current_vz
                yaw_rate = self.current_yaw_rate

            # Stream SET_POSITION_TARGET_LOCAL_NED at 20 Hz
            sp = self.mav.set_position_target_local_ned_encode(
                time_boot_ms=int(t_now * 1000) & 0xFFFFFFFF,
                target_system=ProtocolContract.TARGET_SYSTEM_ID,
                target_component=ProtocolContract.CUBE_COMPID,
                coordinate_frame=ProtocolContract.MAV_FRAME_BODY_NED,
                type_mask=ProtocolContract.VELOCITY_MASK,
                x=0.0, y=0.0, z=0.0,
                vx=vx, vy=vy, vz=vz,
                afx=0.0, afy=0.0, afz=0.0,
                yaw=0.0, yaw_rate=yaw_rate
            )
            payload = sp.pack(self.mav)
            try:
                self.sock.sendto(payload, self.px4_target)
            except Exception:
                pass

            # 1 Hz Companion Heartbeat
            if t_now - last_hb >= 1.0:
                last_hb = t_now
                hb = self.mav.heartbeat_encode(
                    type=mavlink2.MAV_TYPE_ONBOARD_CONTROLLER,
                    autopilot=mavlink2.MAV_AUTOPILOT_INVALID,
                    base_mode=0,
                    custom_mode=0,
                    system_status=mavlink2.MAV_STATE_ACTIVE
                )
                try:
                    self.sock.sendto(hb.pack(self.mav), self.px4_target)
                except Exception:
                    pass

            time.sleep(ProtocolContract.OFFBOARD_STREAM_INTERVAL_S)

    def _emit_statustext(self, text: str) -> None:
        """Sends STATUSTEXT to MockQGC strictly as MAV_SEVERITY_INFO (6)."""
        raw_bytes = text.encode("utf-8")[:ProtocolContract.MAX_STATUSTEXT_LEN]
        st = self.mav.statustext_encode(
            severity=ProtocolContract.MAV_SEVERITY_INFO,
            text=raw_bytes
        )
        if self.sock:
            try:
                self.sock.sendto(st.pack(self.mav), self.qgc_target)
            except Exception:
                pass
