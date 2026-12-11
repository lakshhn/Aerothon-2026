"""
manual_rpi/stealth_logging.py — Dynamic Logging & Stealth Controller
=====================================================================
Encapsulates MAVLink STATUSTEXT logging, strict severity gating (INFO 6 only),
50-byte null-padded raw payload formatting, and dynamic on-the-fly stealth mode.

Subsystem R3: Dynamic Logging & Stealth Control
- Test Mode: Normal INFO logs (MAV_SEVERITY_INFO = 6) confirming command RX,
  actuation execution, deadman auto-hover braking, and emergency stop.
  Severities 0..5 (Emergency..Warning, Notice) and 7 (Debug) are strictly rejected
  to prevent QGC HUD popup dialogs or audio alerts.
- Stealth Mode: 100% suppression of STATUSTEXT packets (zero telemetry footprint
  on GCS) while all flight control and safeguard loops continue at full rate.
- Dynamic On-the-Fly Toggle: Instantaneous mode transitions via CMD_TOGGLE_STEALTH (15).
  Asymmetric announcement: Announces when restoring Test Mode; completely silent
  when entering Stealth Mode.
- Payload Buffer: Clamped to <= 50 bytes with UTF-8 character boundary safety,
  padded to exactly 50 bytes with null characters (.ljust(50, b'\\x00')).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import logging
import os
import socket
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

# Enforce MAVLink 2.0 globally
os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import common as mavlink2

try:
    from .config import (
        ACTION_NAMES,
        MAV_SEVERITY_INFO,
        STATUSTEXT_MAX_LEN,
        STEALTH_FLAG_OFF,
        STEALTH_FLAG_ON,
        STEALTH_FLAG_TOGGLE,
        ActionCode,
        is_severity_allowed as config_is_severity_allowed,
    )
except ImportError:
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from config import (
        ACTION_NAMES,
        MAV_SEVERITY_INFO,
        STATUSTEXT_MAX_LEN,
        STEALTH_FLAG_OFF,
        STEALTH_FLAG_ON,
        STEALTH_FLAG_TOGGLE,
        ActionCode,
        is_severity_allowed as config_is_severity_allowed,
    )

log = logging.getLogger("manual_rpi.stealth_logging")

# ==============================================================================
# PROTOCOL CONSTANTS & MESSAGE TEMPLATES
# ==============================================================================

# Standard STATUSTEXT message templates
STATUSTEXT_RX_TEMPLATE: str = "[RPi5 RX] Cmd: {name} (id={action_id})"
STATUSTEXT_EXEC_TEMPLATE: str = "[RPi5->Cube] Executed: {name}"
STATUSTEXT_EXEC_DETAILS_TEMPLATE: str = "[RPi5->Cube] Executed: {name} ({details})"
STATUSTEXT_DEADMAN_MSG: str = "[RPi5] Deadman brake: Auto-hover engaged"
STATUSTEXT_STOP_MSG: str = "[RPi5->Cube] Executed: STOP_HOVER"
STATUSTEXT_STOP_EMERGENCY_MSG: str = "[RPi5] Emergency stop: Velocity zeroed"
STATUSTEXT_MODE_TEST_MSG: str = "[RPi5] Dynamic mode: TEST MODE (INFO)"


class StealthMode(IntEnum):
    """Enumeration of operational stealth states."""
    TEST_MODE = 0       # Verbose STATUSTEXT logging active (severity 6 only)
    STEALTH_MODE = 1    # 100% total suppression of STATUSTEXT messages


# ==============================================================================
# SEVERITY GATING & BUFFER FORMATTING UTILITIES
# ==============================================================================

def is_severity_allowed(severity: int) -> bool:
    """Validate that severity complies strictly with MAV_SEVERITY_INFO (6).

    Severities 0..5 (Emergency..Notice) are rejected to prevent QGroundControl
    HUD alert banners, yellow warnings, or synthesized voice alerts.
    Severity 7 (Debug) is rejected to avoid console clutter.

    Args:
        severity: MAVLink severity integer (0..7).

    Returns:
        True if and only if severity == 6 (MAV_SEVERITY_INFO).
    """
    return severity == MAV_SEVERITY_INFO


def format_statustext(message: Any) -> bytes:
    """Clamp message to strictly <= 50 bytes UTF-8 (backwards compatible).

    Args:
        message: String or stringifiable object.

    Returns:
        UTF-8 encoded bytes clamped to <= 50 bytes.
    """
    if isinstance(message, bytes):
        encoded = message
    else:
        encoded = str(message).encode("utf-8", errors="replace")

    if len(encoded) > STATUSTEXT_MAX_LEN:
        encoded = encoded[:STATUSTEXT_MAX_LEN]
    return encoded


def format_statustext_payload(message: Any, pad_null: bool = True) -> bytes:
    """Format, clamp, and null-pad message buffer to exactly 50 bytes.

    Provides UTF-8 character boundary safety: if slicing at byte 50 cuts across
    a multibyte character, the dangling incomplete bytes are stripped cleanly
    before right-padding with null bytes (b'\\x00').

    Args:
        message: String, bytes, or stringifiable object.
        pad_null: If True, right-pads buffer to STATUSTEXT_MAX_LEN (50) with 0x00.

    Returns:
        Safe UTF-8 byte buffer (length exactly 50 if pad_null=True).
    """
    if isinstance(message, bytes):
        encoded = message
    else:
        encoded = str(message).encode("utf-8", errors="replace")

    if len(encoded) > STATUSTEXT_MAX_LEN:
        encoded = encoded[:STATUSTEXT_MAX_LEN]

    # Validate UTF-8 character boundary
    try:
        encoded.decode("utf-8")
    except UnicodeDecodeError:
        # Dangling multibyte sequence at boundary: strip cleanly
        encoded = encoded.decode("utf-8", errors="ignore").encode("utf-8")

    if pad_null:
        return encoded.ljust(STATUSTEXT_MAX_LEN, b"\x00")
    return encoded


# ==============================================================================
# AUDIT TELEMETRY COUNTERS
# ==============================================================================

@dataclass
class StealthLoggingStats:
    """Telemetry audit counters tracking dynamic logging behavior."""
    emitted_count: int = 0
    suppressed_count: int = 0
    blocked_severity_count: int = 0
    last_message: Optional[str] = None
    last_severity: Optional[int] = None
    last_emit_time: float = 0.0


# ==============================================================================
# CORE CONTROLLER CLASS
# ==============================================================================

class StealthLogController:
    """Thread-safe dynamic logging and stealth state controller.

    Manages:
    - Thread-safe stealth state transitions.
    - Strict severity filtering (strictly permits MAV_SEVERITY_INFO = 6 only).
    - 50-byte null-padded raw buffer generation (.ljust(50, b'\\x00')).
    - Multi-sink dispatch (QGC UDP target, MAVLink connection, and local callbacks).
    - Asymmetric dynamic mode announcements (announces on entering Test Mode,
      silent on entering Stealth Mode to maintain 0-byte stealth contract).
    """

    def __init__(
        self,
        stealth_enabled: bool = False,
        qgc_target: Optional[Tuple[str, int]] = None,
        mav_connection: Optional[Any] = None,
        log_callback: Optional[Callable[[str, int], None]] = None,
        action_names: Optional[Dict[int, str]] = None,
        enforce_strict_severity: bool = True,
        sock: Optional[socket.socket] = None,
    ) -> None:
        """Initialize the StealthLogController.

        Args:
            stealth_enabled: Initial stealth state (True = stealth, False = test mode).
            qgc_target: Optional (host, port) tuple to stream STATUSTEXT UDP packets to.
            mav_connection: Optional pymavlink connection object.
            log_callback: Optional local callable receiving (text, severity).
            action_names: Optional action ID -> action name mapping dictionary.
            enforce_strict_severity: If True, blocks any severity other than INFO (6).
            sock: Optional existing UDP socket to reuse for qgc_target transmissions.
        """
        self._lock = threading.RLock()
        self._stealth_enabled: bool = bool(stealth_enabled)
        self.qgc_target: Optional[Tuple[str, int]] = qgc_target
        self.mav_connection: Optional[Any] = mav_connection
        self.log_callback: Optional[Callable[[str, int], None]] = log_callback
        self.enforce_strict_severity: bool = enforce_strict_severity

        self.action_names: Dict[int, str] = dict(action_names or ACTION_NAMES)

        # MAVLink encoder for UDP packet construction
        self.mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=191)

        # UDP socket management
        self._sock: Optional[socket.socket] = sock
        self._owns_sock: bool = False
        if self._sock is None and self.qgc_target is not None:
            try:
                self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._owns_sock = True
            except Exception as exc:
                log.debug("Failed opening UDP socket for qgc_target: %s", exc)

        # Telemetry statistics
        self._stats = StealthLoggingStats()

    # --------------------------------------------------------------------------
    # State Inspection Properties
    # --------------------------------------------------------------------------

    @property
    def is_stealth(self) -> bool:
        """True if stealth mode is currently active."""
        with self._lock:
            return self._stealth_enabled

    @property
    def stealth_enabled(self) -> bool:
        """Current stealth mode status."""
        with self._lock:
            return self._stealth_enabled

    @stealth_enabled.setter
    def stealth_enabled(self, val: bool) -> None:
        self.set_stealth(bool(val))

    @property
    def stats(self) -> StealthLoggingStats:
        """Audit statistics dataclass."""
        with self._lock:
            return self._stats

    # --------------------------------------------------------------------------
    # State Mutation Methods
    # --------------------------------------------------------------------------

    def set_stealth(self, enabled: bool) -> bool:
        """Explicitly set stealth mode state with asymmetric announcement.

        - Transitioning from Stealth -> Test Mode emits '[RPi5] Dynamic mode: TEST MODE (INFO)'
        - Transitioning from Test -> Stealth Mode is completely silent (0 STATUSTEXT packets).

        Args:
            enabled: True to enable stealth, False to enable test mode.

        Returns:
            The newly active stealth boolean state.
        """
        with self._lock:
            prev = self._stealth_enabled
            self._stealth_enabled = bool(enabled)
            if prev and not self._stealth_enabled:
                # Transitioning from Stealth -> Test Mode: announce
                self._emit_locked(STATUSTEXT_MODE_TEST_MSG, MAV_SEVERITY_INFO)
            return self._stealth_enabled

    def toggle_stealth(self) -> bool:
        """Invert stealth state dynamically.

        Returns:
            The newly active stealth boolean state.
        """
        with self._lock:
            self._stealth_enabled = not self._stealth_enabled
            if not self._stealth_enabled:
                self._emit_locked(STATUSTEXT_MODE_TEST_MSG, MAV_SEVERITY_INFO)
            return self._stealth_enabled

    def handle_command(self, param2: Optional[float] = None) -> bool:
        """Process CMD_TOGGLE_STEALTH command long parameter 2.

        Args:
            param2: STEALTH_FLAG_ON (1.0) to force stealth mode active.
                    STEALTH_FLAG_OFF (0.0), STEALTH_FLAG_TOGGLE (-1.0), or None
                    to dynamically invert/toggle the current state.

        Returns:
            The resulting stealth boolean state.
        """
        if param2 == STEALTH_FLAG_ON:
            return self.set_stealth(True)
        else:
            return self.toggle_stealth()

    # --------------------------------------------------------------------------
    # High-Level Semantic Logging Methods
    # --------------------------------------------------------------------------

    def log_rx(self, action_id: int, name: Optional[str] = None) -> bool:
        """Emit command receipt confirmation log in Test Mode.

        Format: '[RPi5 RX] Cmd: <NAME> (id=<ID>)'

        Args:
            action_id: ActionCode integer (1..15).
            name: Optional human-readable action name override.

        Returns:
            True if log was emitted, False if suppressed or blocked.
        """
        if self.is_stealth:
            self._record_suppression()
            return False
        action_name = name or self.action_names.get(action_id, f"ACTION_{action_id}")
        msg = STATUSTEXT_RX_TEMPLATE.format(name=action_name, action_id=action_id)
        return self.emit(msg, MAV_SEVERITY_INFO)

    def log_exec(
        self,
        action_id: int,
        name: Optional[str] = None,
        details: Optional[str] = None,
    ) -> bool:
        """Emit command execution confirmation log in Test Mode.

        Format: '[RPi5->Cube] Executed: <NAME> (<DETAILS>)'
        or fallback: '[RPi5->Cube] Executed: <NAME>'

        Args:
            action_id: ActionCode integer (1..15).
            name: Optional human-readable action name override.
            details: Optional execution details (e.g. '+1.0m').

        Returns:
            True if log was emitted, False if suppressed or blocked.
        """
        if self.is_stealth:
            self._record_suppression()
            return False
        action_name = name or self.action_names.get(action_id, f"ACTION_{action_id}")
        if details:
            msg = STATUSTEXT_EXEC_DETAILS_TEMPLATE.format(name=action_name, details=details)
            if len(msg.encode("utf-8")) > STATUSTEXT_MAX_LEN:
                msg = STATUSTEXT_EXEC_TEMPLATE.format(name=action_name)
        else:
            msg = STATUSTEXT_EXEC_TEMPLATE.format(name=action_name)
        return self.emit(msg, MAV_SEVERITY_INFO)

    def log_deadman(self) -> bool:
        """Emit deadman auto-hover engagement log in Test Mode.

        Format: '[RPi5] Deadman brake: Auto-hover engaged'

        Returns:
            True if log was emitted, False if suppressed or blocked.
        """
        if self.is_stealth:
            self._record_suppression()
            return False
        return self.emit(STATUSTEXT_DEADMAN_MSG, MAV_SEVERITY_INFO)

    def log_emergency_stop(self) -> bool:
        """Emit emergency stop confirmation log in Test Mode.

        Format: '[RPi5->Cube] Executed: STOP_HOVER'

        Returns:
            True if log was emitted, False if suppressed or blocked.
        """
        if self.is_stealth:
            self._record_suppression()
            return False
        return self.emit(STATUSTEXT_STOP_MSG, MAV_SEVERITY_INFO)

    # --------------------------------------------------------------------------
    # Emission Engine & Multi-Sink Dispatch
    # --------------------------------------------------------------------------

    def emit(self, text: str, severity: int = MAV_SEVERITY_INFO) -> bool:
        """Emit a STATUSTEXT message across registered sinks with strict severity gating.

        Args:
            text: Human-readable message string.
            severity: MAVLink severity code. Must be MAV_SEVERITY_INFO (6).

        Returns:
            True if message was transmitted, False if suppressed or rejected.
        """
        with self._lock:
            return self._emit_locked(text, severity)

    def _emit_locked(self, text: str, severity: int) -> bool:
        # Check stealth mode suppression
        if self._stealth_enabled:
            self._stats.suppressed_count += 1
            return False

        # Strict severity enforcement: strictly allow severity 6 only
        if self.enforce_strict_severity and not is_severity_allowed(severity):
            self._stats.blocked_severity_count += 1
            log.warning("Blocked non-INFO severity %d: '%s'", severity, text)
            return False

        # Format 50-byte null-padded buffer
        raw_payload = format_statustext_payload(text, pad_null=True)

        # 1. Dispatch to local callback hook if registered
        if self.log_callback:
            try:
                self.log_callback(text, severity)
            except Exception as exc:
                log.debug("log_callback invocation failed: %s", exc)

        # 2. Transmit to QGC UDP target if configured
        if self.qgc_target:
            sock = self._sock
            if sock is None:
                try:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self._sock = sock
                    self._owns_sock = True
                except Exception as exc:
                    log.debug("Error creating UDP socket: %s", exc)
            if sock is not None:
                try:
                    st = self.mav.statustext_encode(severity=severity, text=raw_payload)
                    sock.sendto(st.pack(self.mav), self.qgc_target)
                except Exception as exc:
                    log.debug("UDP STATUSTEXT send error: %s", exc)

        # 3. Transmit via pymavlink connection if configured
        if self.mav_connection:
            try:
                self.mav_connection.mav.statustext_send(severity, raw_payload)
            except Exception as exc:
                log.debug("mav_connection STATUSTEXT send error: %s", exc)

        # Update statistics
        self._stats.emitted_count += 1
        self._stats.last_message = text
        self._stats.last_severity = severity
        self._stats.last_emit_time = time.monotonic()
        return True

    def _record_suppression(self) -> None:
        with self._lock:
            self._stats.suppressed_count += 1

    def set_mav_connection(self, mav_connection: Any) -> None:
        """Update active MAVLink master connection."""
        with self._lock:
            self.mav_connection = mav_connection

    def set_qgc_target(self, qgc_target: Optional[Tuple[str, int]]) -> None:
        """Update QGC UDP forwarding destination."""
        with self._lock:
            self.qgc_target = qgc_target
            if self._sock is None and self.qgc_target is not None:
                try:
                    self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self._owns_sock = True
                except Exception:
                    pass

    def set_log_callback(self, log_callback: Optional[Callable[[str, int], None]]) -> None:
        """Update local log event callback."""
        with self._lock:
            self.log_callback = log_callback

    def close(self) -> None:
        """Release allocated socket resources."""
        with self._lock:
            if self._owns_sock and self._sock:
                try:
                    self._sock.close()
                except Exception:
                    pass
                self._sock = None
                self._owns_sock = False


# Class alias for flexibility and test compliance
StealthLogManager = StealthLogController

__all__ = [
    "MAV_SEVERITY_INFO",
    "STATUSTEXT_DEADMAN_MSG",
    "STATUSTEXT_EXEC_DETAILS_TEMPLATE",
    "STATUSTEXT_EXEC_TEMPLATE",
    "STATUSTEXT_MAX_LEN",
    "STATUSTEXT_MODE_TEST_MSG",
    "STATUSTEXT_RX_TEMPLATE",
    "STATUSTEXT_STOP_EMERGENCY_MSG",
    "STATUSTEXT_STOP_MSG",
    "STEALTH_FLAG_OFF",
    "STEALTH_FLAG_ON",
    "STEALTH_FLAG_TOGGLE",
    "StealthLogController",
    "StealthLogManager",
    "StealthLoggingStats",
    "StealthMode",
    "format_statustext",
    "format_statustext_payload",
    "is_severity_allowed",
]
