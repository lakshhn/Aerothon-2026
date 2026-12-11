"""
manual_rpi/teleop_sender.py — Laptop Background Hotkey Teleop Sender
=====================================================================
Runs on the Ground Station laptop in the background while QGroundControl (QGC)
has active window focus. Uses non-root global keystroke capture via pynput on
X11 (with headless CLI fallback), 3-tier NumLock-invariant key resolution,
5 Hz rate limiting with 0ms emergency stop override, 16-bit rolling sequence
numbering, and MAVLink 2.0 COMMAND_LONG + NAMED_VALUE_INT + 1 Hz GCS Heartbeat.
"""

from __future__ import annotations

import argparse
import logging
import os
import select
import socket
import sys
import threading
import time
from typing import Any, Callable, List, Optional

from manual_rpi.config import (
    ACTION_NAMES,
    ActionCode,
    COMMAND_CONFIRMATION,
    COMMAND_METADATA,
    DEFAULT_QGC_FORWARDING_TARGET,
    DEFAULT_STEALTH_MODE,
    DEFAULT_UDP_TARGET,
    GCS_COMPID,
    GCS_HEARTBEAT_INTERVAL_S,
    GCS_SYSID,
    INTER_KEY_GUARD_S,
    KEY_DEBOUNCE_INTERVAL_S,
    MAV_AUTOPILOT_INVALID,
    MAV_CMD_USER_1,
    MAV_STATE_ACTIVE,
    MAV_TYPE_GCS,
    NAMED_VALUE_INT_NAME,
    RateLimiter,
    STEALTH_FLAG_OFF,
    STEALTH_FLAG_ON,
    STOP_OVERRIDE_DELAY_S,
    SequenceCounter,
    TARGET_COMPONENT_ID,
    TARGET_SYSTEM_ID,
    TELEMETRY_RADIO_BAUD,
    TELEMETRY_RADIO_SERIAL_PORT,
    resolve_key_event,
    resolve_serial_port,
)

# Enforce MAVLink 2.0 globally
os.environ["MAVLINK20"] = "1"

logger = logging.getLogger("manual_rpi.teleop_sender")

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
# FALLBACK KEYCODE / KEY DEFINITIONS (FOR HEADLESS & TESTING ENVIRONMENTS)
# ==============================================================================

class FallbackKeyCode:
    """Mock KeyCode for headless environments when pynput is unavailable."""
    def __init__(self, char: Optional[str] = None, vk: Optional[int] = None) -> None:
        self.char = char
        self.vk = vk
        self.name = None

    def __repr__(self) -> str:
        return f"<FallbackKeyCode char={self.char!r} vk={self.vk!r}>"


class FallbackKey:
    """Mock Key enumeration for headless environments when pynput is unavailable."""
    shift = "shift"
    shift_l = "shift_l"
    shift_r = "shift_r"
    space = "space"
    pause = "pause"
    enter = "enter"
    page_up = "page_up"
    page_down = "page_down"
    f1 = "f1"
    f2 = "f2"
    f3 = "f3"
    f4 = "f4"
    f5 = "f5"
    f6 = "f6"
    f7 = "f7"
    f8 = "f8"
    f9 = "f9"
    f10 = "f10"
    f11 = "f11"
    f12 = "f12"


# Expose standard key classes
KeyCode = keyboard.KeyCode if PYNPUT_AVAILABLE and hasattr(keyboard, "KeyCode") else FallbackKeyCode
Key = keyboard.Key if PYNPUT_AVAILABLE and hasattr(keyboard, "Key") else FallbackKey


# ==============================================================================
# TELEOP SENDER CLASS
# ==============================================================================

class TeleopSender:
    """Non-root background teleoperation keystroke sender communicating via MAVLink.

    Captures keystrokes globally via pynput on X11 while QGC has window focus,
    resolves them using 3-tier NumLock-invariant mapping, enforces 5 Hz rate
    limiting with 0ms emergency stop override, and transmits MAVLink 2.0
    COMMAND_LONG (#31010), redundant NAMED_VALUE_INT (#253), and 1.0 Hz GCS
    heartbeats over UDP or serial.
    """

    def __init__(
        self,
        target_url: str = DEFAULT_UDP_TARGET,
        baudrate: int = TELEMETRY_RADIO_BAUD,
        sysid: int = GCS_SYSID,
        compid: int = GCS_COMPID,
        target_sysid: int = TARGET_SYSTEM_ID,
        target_compid: int = TARGET_COMPONENT_ID,
        layout_mode: str = "aviation",
        rate_limiter: Optional[RateLimiter] = None,
        seq_counter: Optional[SequenceCounter] = None,
        auto_connect: bool = False,
        stealth_mode: bool = DEFAULT_STEALTH_MODE,
        dry_run: bool = False,
    ) -> None:
        self.target_url: str = target_url
        self.baudrate: int = baudrate
        self.sysid: int = sysid
        self.compid: int = compid
        self.target_sysid: int = target_sysid
        self.target_compid: int = target_compid
        self.layout_mode: str = layout_mode
        self.dry_run: bool = bool(dry_run)

        # Rate limiting & Sequence counting
        self.rate_limiter: RateLimiter = rate_limiter or RateLimiter(
            debounce_interval_s=KEY_DEBOUNCE_INTERVAL_S,
            guard_interval_s=INTER_KEY_GUARD_S,
            stop_override_delay_s=STOP_OVERRIDE_DELAY_S,
        )
        self.seq_counter: SequenceCounter = seq_counter or SequenceCounter(start=0)

        # Operational state (respect TELEOP_STEALTH environment variable if set)
        env_stealth = os.getenv("TELEOP_STEALTH")
        if env_stealth is not None:
            self.stealth_mode: bool = env_stealth.strip() in ("1", "true", "True")
        else:
            self.stealth_mode = bool(stealth_mode)

        self._shift_pressed: bool = False
        self._running: bool = False
        self._connected: bool = False
        self.master: Optional[Any] = None

        # Concurrency & Heartbeat
        self._socket_lock: threading.Lock = threading.Lock()
        self._hb_thread: Optional[threading.Thread] = None
        self._hb_stop_event: threading.Event = threading.Event()
        self.heartbeat_interval_s: float = GCS_HEARTBEAT_INTERVAL_S

        # Pynput listener handle
        self._listener: Optional[Any] = None

        # Telemetry statistics & callbacks
        self._cmd_count: int = 0
        self._last_cmd_id: Optional[int] = None
        self._last_cmd_name: Optional[str] = None
        self._last_send_time: float = 0.0
        self._on_command_callbacks: List[Callable[[int, float, int], None]] = []

        if auto_connect:
            self.connect()

    # --------------------------------------------------------------------------
    # Properties
    # --------------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        """Returns True if the MAVLink transport link is currently active."""
        with self._socket_lock:
            return self._connected and (self.master is not None)

    @property
    def cmd_count(self) -> int:
        """Total number of successfully transmitted teleop commands."""
        return self._cmd_count

    @property
    def last_cmd_id(self) -> Optional[int]:
        """Action ID of the most recently transmitted command."""
        return self._last_cmd_id

    @property
    def last_cmd_name(self) -> Optional[str]:
        """Name of the most recently transmitted command."""
        return self._last_cmd_name

    @property
    def last_send_time(self) -> float:
        """Monotonic timestamp of the most recent transmission."""
        return self._last_send_time

    @property
    def shift_pressed(self) -> bool:
        """True if Shift modifier is currently held."""
        return self._shift_pressed

    @property
    def seq(self) -> int:
        """Current sequence counter value."""
        return self.seq_counter.current

    # --------------------------------------------------------------------------
    # Connection Management & Auto-Reconnection
    # --------------------------------------------------------------------------

    def connect(self) -> bool:
        """Establish MAVLink connection to the telemetry radio or QGC UDP bridge.

        Thread-safe: uses mutex lock to protect connection creation.
        """
        with self._socket_lock:
            return self._connect_locked()

    def _connect_locked(self) -> bool:
        """Internal connection logic holding _socket_lock."""
        if getattr(self, "dry_run", False):
            logger.info("Dry-run mode active in TeleopSender: skipping MAVLink connection")
            self._connected = True
            return True

        if not PYMAVLINK_AVAILABLE:
            logger.error("'pymavlink' is not installed! Cannot connect.")
            return False

        # Close existing connection if any
        if self.master is not None:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None

        try:
            logger.info(
                "Establishing MAVLink connection to %s (sysid=%d, compid=%d)...",
                self.target_url, self.sysid, self.compid,
            )

            # Determine whether target is serial port or network URL
            if self.target_url.startswith(("/dev/", "COM")):
                self.master = mavutil.mavlink_connection(
                    self.target_url,
                    baud=self.baudrate,
                    source_system=self.sysid,
                    source_component=self.compid,
                )
            else:
                self.master = mavutil.mavlink_connection(
                    self.target_url,
                    source_system=self.sysid,
                    source_component=self.compid,
                )

            self._connected = True
            logger.info("MAVLink connection established successfully to %s", self.target_url)

            # Start 1.0 Hz GCS Heartbeat daemon thread
            self._start_heartbeat()
            return True

        except Exception as err:
            logger.warning("Failed to establish MAVLink connection to %s: %s", self.target_url, err)
            self.master = None
            self._connected = False
            return False

    def _handle_socket_error(self, err: Exception) -> None:
        """Handles socket/link transmission failure by invalidating connection for auto-reconnect."""
        with self._socket_lock:
            logger.warning("MAVLink socket error detected (%s). Resetting link for auto-recovery.", err)
            if self.master is not None:
                try:
                    self.master.close()
                except Exception:
                    pass
                self.master = None
            self._connected = False

    def disconnect(self) -> None:
        """Cleanly close connection and stop all worker threads."""
        self.close()

    def close(self) -> None:
        """Clean shutdown of background listener, heartbeat thread, and network sockets."""
        self._running = False
        self.stop_listener()
        self._stop_heartbeat()

        with self._socket_lock:
            if self.master is not None:
                try:
                    self.master.close()
                except Exception:
                    pass
                self.master = None
            self._connected = False

    # --------------------------------------------------------------------------
    # Background 1 Hz GCS Heartbeat Thread
    # --------------------------------------------------------------------------

    def send_heartbeat(self) -> bool:
        """Transmit a single GCS HEARTBEAT packet (sysid=255, compid=190).

        Thread-safe: acquired under _socket_lock to prevent packet interleaving.
        """
        with self._socket_lock:
            if self.master is None:
                return False
            try:
                self.master.mav.heartbeat_send(
                    MAV_TYPE_GCS,
                    MAV_AUTOPILOT_INVALID,
                    0,  # base_mode
                    0,  # custom_mode
                    MAV_STATE_ACTIVE,
                )
                return True
            except Exception as exc:
                logger.debug("Failed to send heartbeat: %s", exc)
                return False

    def _start_heartbeat(self) -> None:
        """Start the background 1.0 Hz GCS heartbeat worker thread."""
        if self._hb_thread is not None and self._hb_thread.is_alive():
            return

        self._running = True
        self._hb_stop_event.clear()

        def _hb_worker() -> None:
            while self._running and not self._hb_stop_event.is_set():
                self.send_heartbeat()
                self._hb_stop_event.wait(timeout=self.heartbeat_interval_s)

        self._hb_thread = threading.Thread(target=_hb_worker, daemon=True, name="GCSHeartbeat")
        self._hb_thread.start()

    def _stop_heartbeat(self) -> None:
        """Stop the background GCS heartbeat thread."""
        self._hb_stop_event.set()
        if self._hb_thread is not None and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=0.6)
            self._hb_thread = None

    # --------------------------------------------------------------------------
    # Command Dispatch & MAVLink Transmission
    # --------------------------------------------------------------------------

    def add_command_callback(self, callback: Callable[[int, float, int], None]) -> None:
        """Register a callback invoked upon successful command dispatch (cmd_id, param2, seq)."""
        self._on_command_callbacks.append(callback)

    def send_command(
        self,
        cmd_id: int | ActionCode,
        custom_param: Optional[float] = None,
        force: bool = False,
        now: Optional[float] = None,
    ) -> bool:
        """Transmit a teleoperation command via MAVLink 2.0 COMMAND_LONG and NAMED_VALUE_INT.

        Args:
            cmd_id: Command Action ID (1..15).
            custom_param: Optional override for param2 (step size or stealth flag).
            force: If True, bypasses the rate limiter (e.g. for testing).
            now: Monotonic timestamp for deterministic testing.

        Returns:
            True if transmitted successfully, False if throttled, rejected, or offline.
        """
        try:
            action_code = ActionCode(int(cmd_id))
        except (ValueError, TypeError):
            logger.warning("Rejected unmapped command ID: %s", cmd_id)
            return False

        if now is None:
            now = time.monotonic()

        # Enforce Rate Limiter & Debounce filter
        if not force and not self.rate_limiter.allow(action_code, now=now):
            return False

        # Handle Dynamic Stealth Toggle state tracking
        if action_code == ActionCode.CMD_TOGGLE_STEALTH:
            self.stealth_mode = not self.stealth_mode
            if custom_param is not None:
                param2_val = float(custom_param)
            else:
                param2_val = STEALTH_FLAG_ON if self.stealth_mode else STEALTH_FLAG_OFF
        else:
            if custom_param is not None:
                param2_val = float(custom_param)
            else:
                # Default magnitude from COMMAND_METADATA
                param2_val = float(COMMAND_METADATA.get(action_code, ("", "", 0.0))[2])

        # Increment rolling 16-bit sequence counter
        seq = self.seq_counter.next_seq()

        # Thread-safe packet transmission with automatic reconnection
        with self._socket_lock:
            if getattr(self, "dry_run", False) and self.master is None:
                pass
            else:
                if self.master is None:
                    if not self._connect_locked():
                        return False

                if self.master is not None:
                    try:
                        # 1. Primary MAVLink 2.0 COMMAND_LONG (command 31010, target comp 191)
                        self.master.mav.command_long_send(
                            self.target_sysid,           # target_system (1 = Cube Orange)
                            self.target_compid,          # target_component (191 = RPi5 Companion Computer)
                            MAV_CMD_USER_1,              # 31010
                            COMMAND_CONFIRMATION,        # 0
                            float(action_code),          # param1: action ID (1.0..15.0)
                            float(param2_val),           # param2: magnitude or stealth flag
                            0.0, 0.0, 0.0, 0.0,          # param3..param6: reserved
                            float(seq),                  # param7: 16-bit rolling sequence number
                        )

                        # 2. Redundant NAMED_VALUE_INT (name b"KEY_CMD\x00", value=action_code)
                        time_boot_ms = int(now * 1000) & 0xFFFFFFFF
                        self.master.mav.named_value_int_send(
                            time_boot_ms,
                            NAMED_VALUE_INT_NAME,
                            int(action_code),
                        )

                    except (socket.error, OSError, Exception) as exc:
                        self._handle_socket_error(exc)
                        return False

        # Update telemetry statistics
        self._cmd_count += 1
        self._last_cmd_id = int(action_code)
        self._last_cmd_name = ACTION_NAMES.get(action_code, str(action_code))
        self._last_send_time = now

        # Invoke registered callbacks
        for cb in self._on_command_callbacks:
            try:
                cb(int(action_code), param2_val, seq)
            except Exception as cb_err:
                logger.debug("Error in on_command callback: %s", cb_err)

        # Print feedback to laptop terminal only (Zero telemetry footprint to QGC)
        self._log_dispatch_terminal(action_code, param2_val, seq)
        return True

    def send_action(self, action_code: int | ActionCode, custom_param: Optional[float] = None) -> bool:
        """Alias for send_command for compatibility with legacy ground tools."""
        return self.send_command(action_code, custom_param=custom_param)

    def _log_dispatch_terminal(self, action_code: ActionCode, param2_val: float, seq: int) -> None:
        """Format and print dispatch telemetry to local laptop stdout only."""
        name = ACTION_NAMES.get(action_code, str(action_code))
        desc = COMMAND_METADATA.get(action_code, ("", "", 0.0))[1]
        t_str = time.strftime("%H:%M:%S")

        stealth_str = " [STEALTH ACTIVE]" if self.stealth_mode else ""
        print(
            f"[{t_str}] >>> DISPATCH [#{seq:05d}]: {name:<14} (ID={int(action_code):2d}, "
            f"param2={param2_val:+.1f}){stealth_str} | {desc}",
            flush=True,
        )

    # --------------------------------------------------------------------------
    # Keystroke Callbacks & Resolution
    # --------------------------------------------------------------------------

    def _is_shift_key(self, key: Any) -> bool:
        """Determine whether a key event represents Shift modifier."""
        if key is None:
            return False
        if key == Key.shift or key == getattr(Key, "shift_r", None) or key == getattr(Key, "shift_l", None):
            return True
        name = getattr(key, "name", None)
        if isinstance(name, str) and name.lower() in ("shift", "shift_r", "shift_l"):
            return True
        return False

    def on_press(self, key: Any) -> Optional[bool]:
        """Key press event callback invoked by pynput Listener."""
        if self._is_shift_key(key):
            self._shift_pressed = True
            return None

        cmd_id = resolve_key_event(
            key,
            shift_pressed=self._shift_pressed,
            layout_mode=self.layout_mode,
        )
        if cmd_id is not None:
            self.send_command(cmd_id)
        return None

    def on_release(self, key: Any) -> Optional[bool]:
        """Key release event callback invoked by pynput Listener."""
        if self._is_shift_key(key):
            self._shift_pressed = False
            return None
        return None

    # --------------------------------------------------------------------------
    # Listener Lifecycle (X11 Non-Root Background & Fallback)
    # --------------------------------------------------------------------------

    def start_listener(self) -> bool:
        """Start the background pynput keyboard listener.

        Runs passively on X11 via XRecord without root privileges even while
        QGC has full window focus and active user interaction.

        Returns:
            True if listener started, False if unavailable or error.
        """
        if not PYNPUT_AVAILABLE:
            logger.warning("'pynput' is not available in environment. Use headless/CLI fallback.")
            return False

        try:
            self._listener = keyboard.Listener(
                on_press=self.on_press,
                on_release=self.on_release,
            )
            self._listener.daemon = True
            self._listener.start()
            logger.info("Global background keystroke listener active.")
            return True
        except Exception as err:
            logger.warning("Failed to start pynput listener (%s). Falling back to headless/CLI mode.", err)
            self._listener = None
            return False

    def stop_listener(self) -> None:
        """Stop the pynput keyboard listener if running."""
        if self._listener is not None:
            try:
                self._listener.stop()
            except Exception:
                pass
            self._listener = None

    # --------------------------------------------------------------------------
    # Headless / Interactive CLI Fallback Engine
    # --------------------------------------------------------------------------

    def run_cli_fallback(self) -> None:
        """Interactive terminal loop for headless environments without X11.

        Reads key characters from stdin and dispatches flight nudges directly.
        """
        print("\n" + "=" * 70)
        print(" [HEADLESS / CLI INTERACTIVE TELEOP MODE]")
        print(" Type NumPad characters or commands and press Enter (or single key if tty):")
        print("   8: Fwd | 2: Back | 4: Left | 6: Right | 9: Climb | 7: Descend")
        print("   1: YawL | 3: YawR | 5/Space: STOP | /: Stealth Toggle | q: Quit")
        print("=" * 70 + "\n", flush=True)

        is_tty = sys.stdin.isatty()
        old_settings = None

        try:
            if is_tty:
                import termios
                import tty
                old_settings = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())

            while self._running:
                char = None
                if is_tty:
                    # Non-blocking character read with select
                    r, _, _ = select.select([sys.stdin], [], [], 0.1)
                    if r:
                        char = sys.stdin.read(1)
                else:
                    # Line-based input for non-interactive / piped stdin
                    line = sys.stdin.readline()
                    if not line:
                        break
                    char = line.strip()

                if not char:
                    continue

                if char.lower() in ("q", "quit", "exit"):
                    print("\n[CLI] Exiting teleoperation.")
                    break

                # Resolve and send command
                cmd_id = resolve_key_event(char, layout_mode=self.layout_mode)
                if cmd_id is not None:
                    self.send_command(cmd_id)
                else:
                    print(f"[CLI] Ignored unrecognized key: {char!r}", flush=True)

        except (KeyboardInterrupt, EOFError):
            print("\n[CLI] Teleoperation stopped by user.", flush=True)
        finally:
            if is_tty and old_settings is not None:
                import termios
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    # --------------------------------------------------------------------------
    # Main Event Loop
    # --------------------------------------------------------------------------

    def run(self, headless: bool = False) -> None:
        """Run the teleoperation sender main loop.

        Args:
            headless: If True, forces CLI interactive fallback without attempting pynput.
        """
        self._running = True
        self.connect()

        listener_started = False
        if not headless:
            listener_started = self.start_listener()

        try:
            if listener_started:
                print_cheatsheet()
                print(f"[TELEOP SENDER] Listening in background on {self.target_url}...")
                print("[TELEOP SENDER] Keep QGroundControl focused and active. Press Ctrl+C to stop.\n")
                while self._running:
                    time.sleep(0.1)
            else:
                self.run_cli_fallback()

        except KeyboardInterrupt:
            print("\n[STOP] Teleop sender interrupted by user.")
        finally:
            self.close()


# Backward compatibility alias
KeyCommandSender = TeleopSender


# ==============================================================================
# CHEAT SHEET & CLI INTERFACE
# ==============================================================================

def print_cheatsheet() -> None:
    """Prints the operator key binding cheat sheet to stdout."""
    print("=" * 72)
    print("          MANUAL DRONE TELEOPERATION SENDER (manual_rpi)")
    print("=" * 72)
    print(f" {'KEY SHORTCUT':<16} | {'NUMPAD':<10} | {'ACTION':<14} | {'DESCRIPTION'}")
    print("-" * 72)
    print(f" {'PageUp / F3':<16} | {'Num 9':<10} | {'CLIMB':<14} | Climb altitude (+0.5m)")
    print(f" {'PageDown / F4':<16} | {'Num 7 / 3':<10} | {'DESCEND':<14} | Descend altitude (-0.5m)")
    print(f" {'F9':<16} | {'Num 8':<10} | {'FORWARD':<14} | Move forward (+1.0m)")
    print(f" {'F10':<16} | {'Num 2':<10} | {'BACKWARD':<14} | Move backward (-1.0m)")
    print(f" {'F11':<16} | {'Num 4':<10} | {'LEFT':<14} | Move left (-0.5m)")
    print(f" {'Shift+F11':<16} | {'Num 6':<10} | {'RIGHT':<14} | Move right (+0.5m)")
    print(f" {'F1':<16} | {'Num 1':<10} | {'YAW_LEFT':<14} | Rotate yaw CCW (-15 deg)")
    print(f" {'F2':<16} | {'Num 3':<10} | {'YAW_RIGHT':<14} | Rotate yaw CW (+15 deg)")
    print(f" {'Space / Pause':<16} | {'Num 5':<10} | {'STOP_HOVER':<14} | Emergency Stop / Zero velocity")
    print(f" {'F5 / ` / ~':<16} | {'Num /':<10} | {'TOGGLE_STEALTH':<14}| Toggle Test Mode vs Stealth Mode")
    print(f" {'F8':<16} | {'Num 5 (alt)':<10} | {'SKIP_PHASE':<14} | Advance mission phase")
    print(f" {'F12':<16} | {'Num 0':<10} | {'PAYLOAD_DROP':<14} | Release payload / servo AUX9")
    print(f" {'F7':<16} | {'Num .':<10} | {'QR_LOCK':<14} | QR marker lock / center")
    print(f" {'F6':<16} | {'Num *':<10} | {'LAND':<14} | Precision landing descent")
    print("=" * 72)
    print(" * Note: Operates globally in background while QGroundControl is clicked.")
    print(" * Telemetry link shared over QGC MAVLink Forwarding UDP (127.0.0.1:14550).")
    print("=" * 72 + "\n")


def build_arg_parser() -> argparse.ArgumentParser:
    """Build command line argument parser for teleop_sender.py."""
    parser = argparse.ArgumentParser(
        description="Laptop Background Hotkey Teleop Sender for PX4 / Cube Orange via QGC",
    )
    parser.add_argument(
        "--udp", type=str, default=None,
        help=f"UDP target for MAVLink transmission (default: {DEFAULT_QGC_FORWARDING_TARGET})",
    )
    parser.add_argument(
        "--target", type=str, default=None,
        help="Alias for --udp or connection target URL",
    )
    parser.add_argument(
        "--serial", type=str, default=None,
        help=f"Direct serial port for telemetry radio pass-through (e.g. {TELEMETRY_RADIO_SERIAL_PORT})",
    )
    parser.add_argument(
        "--baud", type=int, default=TELEMETRY_RADIO_BAUD,
        help=f"Serial baud rate for telemetry radio (default: {TELEMETRY_RADIO_BAUD})",
    )
    parser.add_argument(
        "--sysid", type=int, default=GCS_SYSID,
        help=f"GCS Sender System ID (default: {GCS_SYSID})",
    )
    parser.add_argument(
        "--compid", type=int, default=GCS_COMPID,
        help=f"GCS Sender Component ID (default: {GCS_COMPID})",
    )
    parser.add_argument(
        "--target-sysid", type=int, default=TARGET_SYSTEM_ID,
        help=f"Target Flight Controller System ID (default: {TARGET_SYSTEM_ID})",
    )
    parser.add_argument(
        "--target-compid", type=int, default=TARGET_COMPONENT_ID,
        help=f"Target Companion Computer Component ID (default: {TARGET_COMPONENT_ID})",
    )
    parser.add_argument(
        "--layout", type=str, default="aviation", choices=["aviation", "vertical"],
        help="Keypad layout mode: 'aviation' (Num 3 = Yaw Right) or 'vertical' (Num 3 = Descend)",
    )
    parser.add_argument(
        "--cli", "--headless", action="store_true", dest="headless",
        help="Run in interactive CLI mode instead of background X11 keystroke listener",
    )
    parser.add_argument(
        "--stealth", action="store_true",
        help="Start in stealth mode (suppress telemetry notifications)",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Run in simulation / dry-run mode without active hardware or network connection",
    )
    parser.add_argument(
        "--cheatsheet", action="store_true",
        help="Print hotkey cheat sheet and exit",
    )
    parser.add_argument(
        "-v", "--verbose", action="store_true",
        help="Enable verbose debug logging",
    )
    return parser


def main() -> None:
    """Entry point for teleop_sender CLI execution."""
    parser = build_arg_parser()
    args = parser.parse_args()

    # Configure logging
    log_level = logging.DEBUG if args.verbose else logging.INFO
    logging.basicConfig(level=log_level, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")

    if args.cheatsheet:
        print_cheatsheet()
        return

    # Determine connection target
    target_url = DEFAULT_QGC_FORWARDING_TARGET
    if args.serial:
        target_url = resolve_serial_port(args.serial, dry_run=args.dry_run)
    elif args.udp:
        raw = args.udp.strip()
        if raw.startswith(("udp:", "udpout:", "udpin:", "tcp:")):
            target_url = raw
        else:
            target_url = f"udpout:{raw}"
    elif args.target:
        target_url = args.target.strip()

    sender = TeleopSender(
        target_url=target_url,
        baudrate=args.baud,
        sysid=args.sysid,
        compid=args.compid,
        target_sysid=args.target_sysid,
        target_compid=args.target_compid,
        layout_mode=args.layout,
        stealth_mode=args.stealth,
        dry_run=args.dry_run,
    )

    sender.run(headless=args.headless)


if __name__ == "__main__":
    main()
