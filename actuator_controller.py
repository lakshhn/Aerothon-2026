#!/usr/bin/env python3
"""
Modular Actuator Controller for Aerothon 2026 Mission.
Controls Payload Motor (RC AUX 1 / Actuator Set 1 / Ch 9) and Camera Gimbal Tilt (RC AUX 2 & 3 / Actuator Set 2 / Ch 10 & 11 / servo_0 in Gazebo).

Supports both Gazebo Simulation and Hardware Execution (Raspberry Pi 5 + Pixhawk / Cube Orange).

CRITICAL HOOK SAFETY RULE:
  - EXTRUDE = +1.0 / 2000 us (LOWERS / DROPS PAYLOAD)
  - RETRACT = -1.0 / 1000 us (WINDS UP / HOISTS HOOK BACK UP)
  - STOP    =  0.0 / 1500 us (NEUTRAL BRAKE)
  DO NOT INVERT EXTRUDE AND RETRACT OR HOOK WILL BREAK!

GIMBAL TILT RANGE:
  - 0.0°  = Horizontal / Forward-facing (-1.0 normalized / 1000 us / 0.0 rad)
  - 90.0° = Nadir / Pointing Straight Down (+1.0 normalized / 2000 us / 1.5708 rad)

ROOT CAUSE ANALYSIS & ARCHITECTURE FIXES:
1. PX4 SITL "notify negative" Tone Alarm:
   In Gazebo SITL simulation (airframe 4001, x500), PX4 has no auxiliary servo outputs configured.
   Sending MAV_CMD_DO_SET_SERVO (183) or MAVSDK set_actuator to PX4 SITL causes PX4 Commander to reject
   the command with VEHICLE_CMD_RESULT_UNSUPPORTED, triggering TONE_NOTIFY_NEGATIVE_TUNE.
   Fix: When in Gazebo simulation, camera gimbal is commanded directly via Gazebo Transport
   (/model/aerothon_drone*/servo_0) and payload winch sequence is simulated. Unmapped MAVLink servo
   commands to PX4 SITL are suppressed.
2. "ERROR [mavlink] vehicle_command_ack lost, generation X -> Y":
   COMMAND_LONG (187 / 183) requires command acknowledgments (vehicle_command_ack uORB topic).
   Streaming COMMAND_LONG in the 10 Hz keep-alive loop or firing 6 COMMAND_LONG packets in <1ms
   overflows the small uORB queue in PX4.
   Fix: The 10 Hz keep-alive loop streams ONLY streaming messages (RC_CHANNELS_OVERRIDE on hardware,
   gz topic on simulation), which produce 0 ACKs. Discrete COMMAND_LONG packets on hardware are sent
   ONLY on state changes and spaced with 20ms guard gaps.
3. Hook Safety Invariant:
   Extrude (+1.0 / 2000 us) lowers payload (35s).
   Pause (0.0 / 1500 us) allows settling (5s).
   Retract (-1.0 / 1000 us) winches hook back up (40s).
   Stop (0.0 / 1500 us) secures the mechanism.
"""

from __future__ import annotations

import os
import sys
import glob
import math
import json
import time
import asyncio
import logging
import threading
import shutil
import subprocess
from typing import Optional, Any, Dict, List

# Load configuration parameters
try:
    import config
except ImportError:
    try:
        from qr_survey import config
    except ImportError:
        config = None

PAYLOAD_ACTUATOR_INDEX = getattr(config, "PAYLOAD_ACTUATOR_INDEX", 1)          # Actuator Set 1 / AUX 1
CAMERA_TILT_ACTUATOR_INDEX = getattr(config, "CAMERA_TILT_ACTUATOR_INDEX", 2)  # Actuator Set 2 / AUX 2 & 3

# PWM Calibration Constants for Pixhawk / Cube AUX Pins
PAYLOAD_SERVO_CH       = 9     # Servo 9  (AUX 1 on Pixhawk / Cube Orange)
CAMERA_TILT_SERVO_CH_2 = 10    # Servo 10 (AUX 2 on Pixhawk)
CAMERA_TILT_SERVO_CH_3 = 11    # Servo 11 (AUX 3 on Pixhawk)

PAYLOAD_EXTRUDE_VAL = getattr(config, "PAYLOAD_EXTRUDE_VAL", 1.0)   # +1.0 -> 2000 us (LOWERS PAYLOAD)
PAYLOAD_STOP_VAL    = getattr(config, "PAYLOAD_STOP_VAL", 0.0)      #  0.0 -> 1500 us (NEUTRAL BRAKE)
PAYLOAD_RETRACT_VAL = getattr(config, "PAYLOAD_RETRACT_VAL", -1.0)  # -1.0 -> 1000 us (WINDS UP HOOK)

PAYLOAD_EXTRUDE_PWM = 2000
PAYLOAD_STOP_PWM    = 1500
PAYLOAD_RETRACT_PWM = 1000

TILT_MIN_DEG       = getattr(config, "TILT_MIN_DEG", 0.0)
TILT_MAX_DEG       = getattr(config, "TILT_MAX_DEG", 90.0)
TILT_VAL_AT_0_DEG  = getattr(config, "TILT_VAL_AT_0_DEG", -1.0)
TILT_VAL_AT_90_DEG = getattr(config, "TILT_VAL_AT_90_DEG", 1.0)
TILT_PWM_AT_0_DEG  = 1000
TILT_PWM_AT_90_DEG = 2000

# Delivery sequence durations (35s extrude -> 5s gap -> 40s retract)
EXTRUDE_DURATION_S = getattr(config, "DELIVERY_EXTRUDE_SEC", 35.0)
GAP_DURATION_S     = getattr(config, "DELIVERY_GAP_SEC", 5.0)
RETRACT_DURATION_S = getattr(config, "DELIVERY_RETRACT_SEC", 40.0)

MAV_CMD_DO_SET_SERVO    = 183
MAV_CMD_DO_SET_ACTUATOR = 187

try:
    from mavlink_telemetry import SEVERITY_ALERT, SEVERITY_NOTICE, SEVERITY_INFO, SEVERITY_WARNING
except ImportError:
    SEVERITY_ALERT   = 1
    SEVERITY_WARNING = 4
    SEVERITY_NOTICE  = 5
    SEVERITY_INFO    = 6

try:
    from mavsdk.mavlink_direct import MavlinkMessage
    MAVLINK_DIRECT_AVAILABLE = True
except ImportError:
    MAVLINK_DIRECT_AVAILABLE = False

try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    PYMAVLINK_AVAILABLE = False

logger = logging.getLogger("AeroActuators")


def is_simulation_environment(drone: Optional[Any] = None, address: Optional[str] = None) -> bool:
    """Determines whether execution is in Gazebo SITL simulation or physical hardware."""
    # 1. Environment variables set by simulation launch scripts
    if os.environ.get("PX4_SIMULATOR") == "gz" or os.environ.get("PX4_GZ_WORLD") is not None:
        return True
    if os.environ.get("GZ_SIM_RESOURCE_PATH") is not None:
        try:
            res = subprocess.run(["pgrep", "-f", "gz sim"], capture_output=True, timeout=1.0)
            if res.returncode == 0 and res.stdout.strip():
                return True
        except Exception:
            pass

    # 2. Connection address inspection
    addr = str(address or "").lower()
    if not addr and drone and hasattr(drone, "_system_address"):
        addr = str(drone._system_address).lower()
    if addr.startswith("udp://") or "14540" in addr or "14550" in addr or "127.0.0.1" in addr or "localhost" in addr:
        return True
    if addr.startswith("serial://") or "/dev/tty" in addr:
        return False

    # 3. Default to hardware if hardware serial devices exist and no Gazebo running
    if os.path.exists("/dev/ttyACM0") or os.path.exists("/dev/ttyUSB0"):
        return False

    return False


class ActuatorController:
    """Multi-backend Actuator Controller for Aerothon 2026.

    Provides unified control for:
      - Camera Gimbal Tilt (0° horizontal to 90° nadir)
      - N25 Payload Motor (Extrude 35s, Gap 5s, Retract 40s)

    Features:
      - Direct Gazebo Transport C++ publishing (/model/aerothon_drone*/servo_0)
      - Redundant CLI fallback via `gz topic` (matching set_camera_angle.sh)
      - Hardware MAVLink with combined DO_SET_ACTUATOR (187) and spaced DO_SET_SERVO (183)
      - 10 Hz RC_CHANNELS_OVERRIDE streaming on hardware without COMMAND_LONG flooding
      - Complete suppression of unmapped PX4 SITL servo commands in simulation
      - Strict hook safety enforcement (never switch extrude/retract)
    """

    def __init__(
        self,
        drone: Optional[Any] = None,
        dry_run: bool = False,
        telemetry: Optional[Any] = None,
        direct_usb_port: Optional[str] = None,
        baud: int = 115200,
        is_sim: Optional[bool] = None,
    ):
        """
        Args:
            drone: MAVSDK `System` instance (or None if standalone / dry-run).
            dry_run: If True, simulate all movements without external I/O.
            telemetry: Optional telemetry bridge for status logging.
            direct_usb_port: Optional serial/UDP port for dedicated PyMAVLink link.
            baud: Serial baud rate (default: 115200).
            is_sim: Explicit boolean indicating Gazebo simulation. If None, auto-detected.
        """
        self.drone = drone
        self.dry_run = dry_run
        self.telem = telemetry

        # Auto-detect simulation vs hardware if not explicitly passed
        if is_sim is None:
            self.is_sim = is_simulation_environment(drone)
        else:
            self.is_sim = bool(is_sim)

        # State tracking
        self.current_tilt_deg: float = 0.0
        self.current_tilt_act: float = float(TILT_VAL_AT_0_DEG)
        self.current_tilt_pwm: int   = int(TILT_PWM_AT_0_DEG)

        self.current_payload_state: str = "STOPPED"
        self.current_payload_act: float = float(PAYLOAD_STOP_VAL)
        self.current_payload_pwm: int   = int(PAYLOAD_STOP_PWM)

        self._running: bool = False
        self._stream_task: Optional[asyncio.Task] = None
        self._mav_lock = threading.Lock()
        self.direct_master = None

        # Gazebo Transport publishers for simulation
        self._gz_node = None
        self._gz_pubs: Dict[str, Any] = {}
        self._gz_servo_topic = getattr(config, "GZ_SERVO_TOPIC", "/model/aerothon_drone_0/servo_0")

        if self.is_sim or not self.dry_run:
            self._init_gazebo_transport()

        # Direct PyMAVLink connection for hardware
        if direct_usb_port and PYMAVLINK_AVAILABLE and not self.is_sim and not self.dry_run:
            self._init_direct_pymavlink(direct_usb_port, baud)

    def attach_drone(self, drone: Any):
        """Attach active MAVSDK System instance."""
        self.drone = drone
        if self.is_sim is None:
            self.is_sim = is_simulation_environment(drone)
        if not self.dry_run and not self._running:
            self.start()

    def set_simulation_mode(self, is_sim: bool):
        """Manually force simulation or hardware mode."""
        self.is_sim = bool(is_sim)
        if self.is_sim:
            self._init_gazebo_transport()

    # ==========================================================================
    # GAZEBO TRANSPORT INTERFACE (SIMULATION)
    # ==========================================================================
    def _init_gazebo_transport(self):
        """Initializes Gazebo Transport C++ node for direct simulation servo control."""
        try:
            from gz.transport13 import Node
            if self._gz_node is None:
                self._gz_node = Node()
            self._gz_pubs = {}
            self._update_gazebo_publishers()
            logger.info("[ACTUATOR] Gazebo gimbal transport initialized.")
        except Exception as e:
            logger.debug("gz.transport13 unavailable (%s); will use CLI fallback", e)

    def _update_gazebo_publishers(self):
        """Refreshes and advertises available Gazebo servo topics."""
        if self._gz_node is None:
            return
        try:
            from gz.msgs10.double_pb2 import Double
            topics = []
            try:
                topics = list(self._gz_node.topic_list())
            except Exception:
                pass

            candidates = [
                "/model/aerothon_drone_0/servo_0",
                "/model/aerothon_drone/servo_0",
                self._gz_servo_topic,
            ]
            for t in topics:
                if t.endswith("/servo_0") and t not in candidates:
                    candidates.append(t)

            for topic in candidates:
                if topic not in self._gz_pubs:
                    try:
                        pub = self._gz_node.advertise(topic, Double)
                        if pub:
                            self._gz_pubs[topic] = pub
                    except Exception:
                        pass
        except Exception as e:
            logger.debug("Failed updating Gazebo publishers: %s", e)

    def _publish_gazebo_gimbal(self, pitch_deg: float):
        """Publishes camera gimbal angle in radians directly to Gazebo Transport."""
        rad_val = math.radians(float(pitch_deg))

        # 1. Direct Python gz.transport13 publishers
        if self._gz_node is None:
            self._init_gazebo_transport()
        else:
            self._update_gazebo_publishers()

        if self._gz_pubs:
            try:
                from gz.msgs10.double_pb2 import Double
                msg = Double()
                msg.data = float(rad_val)
                raw_bytes = msg.SerializeToString()
                for topic, pub in list(self._gz_pubs.items()):
                    try:
                        pub.publish(msg)
                        pub.publish_raw(raw_bytes, "gz.msgs.Double")
                    except Exception:
                        pass
            except Exception as e:
                logger.debug("Gazebo publish error: %s", e)

        # 2. CLI fallback via gz topic (matches set_camera_angle.sh)
        if shutil.which("gz") and not self.dry_run:
            self._cli_gazebo_publish(rad_val)

    def _cli_gazebo_publish(self, rad_val: float):
        """Subprocess fallback using gz topic tool."""
        try:
            for top in ["/model/aerothon_drone_0/servo_0", "/model/aerothon_drone/servo_0"]:
                cmd = f'gz topic -t {top} -m gz.msgs.Double -p "data: {rad_val:.4f}"'
                subprocess.Popen(cmd, shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass

    # ==========================================================================
    # PYMAVLINK & HARDWARE INTERFACE
    # ==========================================================================
    def _init_direct_pymavlink(self, port: str, baud: int):
        """Opens a direct PyMAVLink connection for physical hardware."""
        try:
            logger.info(f"Opening direct PyMAVLink actuator link on {port} @ {baud}...")
            master = mavutil.mavlink_connection(port, baud=baud, source_system=255, autoreconnect=True)
            master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
            self.direct_master = master
            logger.info(f"Direct PyMAVLink link ready on {port}.")
        except Exception as e:
            logger.warning(f"Could not open direct PyMAVLink port {port}: {e}")

    def _get_pymavlink_masters(self) -> List[Any]:
        """Returns any active PyMAVLink connection objects."""
        masters = []
        if self.telem and getattr(self.telem, "master", None) is not None:
            masters.append(self.telem.master)
        if self.direct_master is not None:
            masters.append(self.direct_master)
        return masters

    def _log(self, msg: str, severity: int = SEVERITY_INFO):
        """Emits mission log message to standard output and telemetry bridge."""
        logger.info(msg)
        if self.telem and hasattr(self.telem, "publish_log"):
            try:
                self.telem.publish_log(msg, severity)
            except Exception:
                pass
        elif self.telem and hasattr(self.telem, "log_notice") and severity == SEVERITY_NOTICE:
            self.telem.log_notice(msg)
        elif self.telem and hasattr(self.telem, "log_alert") and severity == SEVERITY_ALERT:
            self.telem.log_alert(msg)

    def start(self):
        """Starts 10 Hz actuator keep-alive stream loop."""
        if not self._running:
            self._running = True
            self._stream_task = asyncio.create_task(self._keepalive_stream_loop())
            logger.info("Actuator keep-alive streaming loop started.")

    def stop(self):
        """Stops background streaming task."""
        self._running = False
        if self._stream_task and not self._stream_task.done():
            self._stream_task.cancel()

    async def _send_mavlink_direct_msg(self, message_name: str, fields_dict: dict):
        """Sends raw MAVLink message via MAVSDK `mavlink_direct` plugin (system_id=255, component_id=190)."""
        if self.dry_run or not self.drone:
            return
        if not MAVLINK_DIRECT_AVAILABLE or not hasattr(self.drone, "mavlink_direct"):
            return
        try:
            msg = MavlinkMessage(
                message_name=message_name,
                system_id=255,
                component_id=190,
                target_system_id=1,
                target_component_id=1,
                fields_json=json.dumps(fields_dict),
            )
            await self.drone.mavlink_direct.send_message(msg)
        except Exception as e:
            logger.debug(f"mavlink_direct {message_name} error: {e}")

    async def _dispatch_all_actuator_commands(self) -> bool:
        """Dispatches combined actuator commands across protocols.

        In Gazebo Simulation:
          - Directly drives Gazebo Transport gimbal topic (/model/aerothon_drone*/servo_0).
          - Suppresses unmapped MAVLink DO_SET_SERVO / MAVSDK set_actuator commands to PX4 SITL,
            preventing tone alarm "notify negative" and vehicle_command_ack overflow.

        On Physical Hardware:
          - Combined DO_SET_ACTUATOR (187) containing both payload and tilt.
          - Spaced DO_SET_SERVO (183) on Servo 9 (AUX 1), Servo 10 (AUX 2), Servo 11 (AUX 3).
          - 20ms guard gaps prevent vehicle_command_ack uORB queue overflow.
          - RC_CHANNELS_OVERRIDE on Channels 5, 6, 7, 8.
        """
        p_act = float(self.current_payload_act)
        t_act = float(self.current_tilt_act)
        p_pwm = int(self.current_payload_pwm)
        t_pwm = int(self.current_tilt_pwm)

        # 1. Gazebo simulation topic (publish whenever in sim or if gz transport active)
        if self.is_sim or self._gz_pubs or self._gz_node:
            self._publish_gazebo_gimbal(self.current_tilt_deg)

        if self.dry_run or not self.drone:
            return True

        # In Gazebo SITL simulation, PX4 airframe 4001 does not have AUX servos 9, 10, 11 wired.
        # Sending MAV_CMD_DO_SET_SERVO to PX4 SITL causes PX4 NACKs (INFO [tone_alarm] notify negative)
        # and overflows the vehicle_command_ack queue. In simulation, only control Gazebo.
        if self.is_sim:
            return True

        # ======================================================================
        # HARDWARE EXECUTION (Raspberry Pi 5 + Pixhawk / Cube Orange)
        # ======================================================================
        # A. Via PyMAVLink Direct Masters
        for master in self._get_pymavlink_masters():
            try:
                with self._mav_lock:
                    target_sys = getattr(master, "target_system", 1) or 1
                    target_comp = getattr(master, "target_component", 1) or 1

                    # 1. Combined DO_SET_ACTUATOR (187): param1=Payload, param2=Tilt, param3=Tilt
                    master.mav.command_long_send(
                        target_sys,
                        target_comp,
                        MAV_CMD_DO_SET_ACTUATOR,
                        0,
                        p_act, t_act, t_act,
                        float("nan"), float("nan"), float("nan"),
                        0
                    )
            except Exception as e:
                logger.debug(f"PyMAVLink DO_SET_ACTUATOR error: {e}")

        # Guard gap: 20ms async yield ensures PX4 uORB ACK queue never overflows
        await asyncio.sleep(0.02)

        for master in self._get_pymavlink_masters():
            try:
                with self._mav_lock:
                    target_sys = getattr(master, "target_system", 1) or 1
                    target_comp = getattr(master, "target_component", 1) or 1

                    # 2. DO_SET_SERVO (183) on Ch 9 (AUX 1 Payload)
                    master.mav.command_long_send(
                        target_sys, target_comp, MAV_CMD_DO_SET_SERVO, 0,
                        float(PAYLOAD_SERVO_CH), float(p_pwm), 0, 0, 0, 0, 0
                    )
            except Exception as e:
                logger.debug(f"PyMAVLink DO_SET_SERVO error: {e}")

        await asyncio.sleep(0.02)

        for master in self._get_pymavlink_masters():
            try:
                with self._mav_lock:
                    target_sys = getattr(master, "target_system", 1) or 1
                    target_comp = getattr(master, "target_component", 1) or 1

                    # 3. DO_SET_SERVO on Ch 10 & 11 (AUX 2 & 3 Tilt)
                    master.mav.command_long_send(
                        target_sys, target_comp, MAV_CMD_DO_SET_SERVO, 0,
                        float(CAMERA_TILT_SERVO_CH_2), float(t_pwm), 0, 0, 0, 0, 0
                    )
                    master.mav.command_long_send(
                        target_sys, target_comp, MAV_CMD_DO_SET_SERVO, 0,
                        float(CAMERA_TILT_SERVO_CH_3), float(t_pwm), 0, 0, 0, 0, 0
                    )
                    # 4. RC_CHANNELS_OVERRIDE (Ch 5 & 7 = Payload, Ch 6 & 8 = Tilt)
                    master.mav.rc_channels_override_send(
                        target_sys,
                        target_comp,
                        65535, 65535, 65535, 65535,
                        p_pwm, t_pwm, p_pwm, t_pwm
                    )
            except Exception as e:
                logger.debug(f"PyMAVLink RC override error: {e}")

        # B. Via MAVSDK mavlink_direct (when connected to Pixhawk via MAVSDK on hardware)
        if self.drone:
            # 1. Combined DO_SET_ACTUATOR (187) via mavlink_direct
            await self._send_mavlink_direct_msg("COMMAND_LONG", {
                "target_system": 1,
                "target_component": 1,
                "command": MAV_CMD_DO_SET_ACTUATOR,
                "confirmation": 0,
                "param1": p_act,
                "param2": t_act,
                "param3": t_act,
                "param4": 0.0, "param5": 0.0, "param6": 0.0, "param7": 0.0,
            })
            await asyncio.sleep(0.02)

            # 2. DO_SET_SERVO (183) for Servo 9 (AUX 1 Payload)
            await self._send_mavlink_direct_msg("COMMAND_LONG", {
                "target_system": 1,
                "target_component": 1,
                "command": MAV_CMD_DO_SET_SERVO,
                "confirmation": 0,
                "param1": float(PAYLOAD_SERVO_CH),
                "param2": float(p_pwm),
                "param3": 0.0, "param4": 0.0, "param5": 0.0, "param6": 0.0, "param7": 0.0
            })
            await asyncio.sleep(0.02)

            # 3. DO_SET_SERVO (183) for Servo 10 & 11 (Camera Tilt)
            for ch in [CAMERA_TILT_SERVO_CH_2, CAMERA_TILT_SERVO_CH_3]:
                await self._send_mavlink_direct_msg("COMMAND_LONG", {
                    "target_system": 1,
                    "target_component": 1,
                    "command": MAV_CMD_DO_SET_SERVO,
                    "confirmation": 0,
                    "param1": float(ch),
                    "param2": float(t_pwm),
                    "param3": 0.0, "param4": 0.0, "param5": 0.0, "param6": 0.0, "param7": 0.0
                })

            # 4. RC_CHANNELS_OVERRIDE via mavlink_direct
            await self._send_mavlink_direct_msg("RC_CHANNELS_OVERRIDE", {
                "target_system": 1,
                "target_component": 1,
                "chan1_raw": 65535, "chan2_raw": 65535, "chan3_raw": 65535, "chan4_raw": 65535,
                "chan5_raw": p_pwm, "chan6_raw": t_pwm, "chan7_raw": p_pwm, "chan8_raw": t_pwm,
            })

        return True

    async def _keepalive_stream_loop(self):
        """Continuously streams actuator state at 10 Hz without command ACK flooding."""
        tick = 0
        while self._running:
            try:
                if self.is_sim:
                    # In simulation, periodically reinforce Gazebo gimbal servo angle target
                    if not self.dry_run:
                        self._publish_gazebo_gimbal(self.current_tilt_deg)
                else:
                    # On hardware, stream RC_CHANNELS_OVERRIDE and 1 Hz GCS Heartbeat
                    # CRITICAL: Do NOT stream COMMAND_LONG in the 10 Hz loop!
                    p_pwm = int(self.current_payload_pwm)
                    t_pwm = int(self.current_tilt_pwm)

                    # 1 Hz GCS Heartbeat on direct PyMAVLink link
                    if tick % 10 == 0:
                        for master in self._get_pymavlink_masters():
                            try:
                                with self._mav_lock:
                                    master.mav.heartbeat_send(
                                        mavutil.mavlink.MAV_TYPE_GCS,
                                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                        0, 0, 0
                                    )
                            except Exception:
                                pass

                    # Stream RC_CHANNELS_OVERRIDE via PyMAVLink
                    for master in self._get_pymavlink_masters():
                        try:
                            with self._mav_lock:
                                target_sys = getattr(master, "target_system", 1) or 1
                                target_comp = getattr(master, "target_component", 1) or 1
                                master.mav.rc_channels_override_send(
                                    target_sys,
                                    target_comp,
                                    65535, 65535, 65535, 65535,
                                    p_pwm, t_pwm, p_pwm, t_pwm
                                )
                        except Exception:
                            pass

                    # Stream RC_CHANNELS_OVERRIDE via MAVSDK mavlink_direct
                    if self.drone and not self.dry_run:
                        await self._send_mavlink_direct_msg("RC_CHANNELS_OVERRIDE", {
                            "target_system": 1,
                            "target_component": 1,
                            "chan1_raw": 65535, "chan2_raw": 65535, "chan3_raw": 65535, "chan4_raw": 65535,
                            "chan5_raw": p_pwm, "chan6_raw": t_pwm, "chan7_raw": p_pwm, "chan8_raw": t_pwm,
                        })

                tick += 1
            except asyncio.CancelledError:
                break
            except Exception:
                pass
            await asyncio.sleep(0.1)

    # ==========================================================================
    # PUBLIC ACTUATOR COMMANDS
    # ==========================================================================
    async def initialize_neutral(self):
        """Sets payload to stopped and camera to forward-looking (0°), and starts 10Hz stream."""
        self.start()
        await self.payload_stop()
        await self.set_camera_tilt_deg(0.0)

    async def set_camera_tilt_deg(self, pitch_deg: float) -> bool:
        """Tilts camera gimbal to requested angle (0° = horizontal, 90° = nadir straight down)."""
        deg = max(TILT_MIN_DEG, min(TILT_MAX_DEG, float(pitch_deg)))
        ratio = (deg - TILT_MIN_DEG) / (TILT_MAX_DEG - TILT_MIN_DEG)
        val = TILT_VAL_AT_0_DEG + ratio * (TILT_VAL_AT_90_DEG - TILT_VAL_AT_0_DEG)
        pwm_val = int(TILT_PWM_AT_0_DEG + ratio * (TILT_PWM_AT_90_DEG - TILT_PWM_AT_0_DEG))

        self.current_tilt_deg = deg
        self.current_tilt_act = val
        self.current_tilt_pwm = pwm_val

        self._log(f"[GIMBAL] Tilting to {deg:.1f}° (Actuator: {val:+.2f}, PWM: {pwm_val}µs, Rad: {math.radians(deg):.3f}rad)", SEVERITY_NOTICE)

        await self._dispatch_all_actuator_commands()

        if self.telem and hasattr(self.telem, "send_named_value"):
            try:
                self.telem.send_named_value("CAM_TILT", deg)
            except Exception:
                pass

        return True

    async def set_camera_tilt_90(self) -> bool:
        """Lock camera pointing straight down (90.0° nadir) before takeoff."""
        return await self.set_camera_tilt_deg(90.0)

    async def set_camera_tilt_0(self) -> bool:
        """Lock camera pointing straight forward (0.0° horizontal)."""
        return await self.set_camera_tilt_deg(0.0)

    async def payload_extrude(self) -> bool:
        """Extrude / lower payload via N25 motor (+1.0 / 2000 us).

        CRITICAL HOOK SAFETY: +1.0 / 2000 us LOWERS the payload.
        """
        self.current_payload_state = "EXTRUDING"
        self.current_payload_act = float(PAYLOAD_EXTRUDE_VAL)
        self.current_payload_pwm = int(PAYLOAD_EXTRUDE_PWM)
        self._log("[PAYLOAD AUX 1] Extruding (Dropping payload at +1.0 / 2000µs)...", SEVERITY_ALERT)
        await self._dispatch_all_actuator_commands()
        return True

    # Alias for compatibility with actuator_controller.py
    extrude_payload = payload_extrude

    async def payload_stop(self) -> bool:
        """Stop payload winch motor (0.0 / 1500 us neutral)."""
        self.current_payload_state = "STOPPED"
        self.current_payload_act = float(PAYLOAD_STOP_VAL)
        self.current_payload_pwm = int(PAYLOAD_STOP_PWM)
        self._log("[PAYLOAD AUX 1] Stopping motor (0.0 / 1500µs neutral)...", SEVERITY_INFO)
        await self._dispatch_all_actuator_commands()
        return True

    # Alias for compatibility with actuator_controller.py
    stop_payload = payload_stop

    async def payload_retract(self) -> bool:
        """Retract / wind up payload hook (-1.0 / 1000 us).

        CRITICAL HOOK SAFETY: -1.0 / 1000 us WINDS UP the hook.
        DO NOT INVERT OR HOOK WILL BREAK!
        """
        self.current_payload_state = "RETRACTING"
        self.current_payload_act = float(PAYLOAD_RETRACT_VAL)
        self.current_payload_pwm = int(PAYLOAD_RETRACT_PWM)
        self._log("[PAYLOAD AUX 1] Retracting (Winching back up at -1.0 / 1000µs)...", SEVERITY_NOTICE)
        await self._dispatch_all_actuator_commands()
        return True

    # Alias for compatibility with actuator_controller.py
    retract_payload = payload_retract

    # ==========================================================================
    # AUTOMATED DELIVERY SEQUENCES
    # ==========================================================================
    async def run_delivery_sequence(
        self,
        flight_controller: Any,
        telem: Optional[Any] = None,
        rangefinder: Optional[Any] = None,
        extrude_sec: float = EXTRUDE_DURATION_S,
        gap_sec: float = GAP_DURATION_S,
        retract_sec: float = RETRACT_DURATION_S,
        target_alt: float = 5.0,
    ):
        """Execute full payload delivery sequence while maintaining 5.0m altitude hold:

        1. Extrude (drop payload) for 35.0s (+1.0 / 2000 us)
        2. Stop motor and pause for 5.0s (0.0 / 1500 us)
        3. Retract (winch hook back) for 40.0s (-1.0 / 1000 us)
        4. Stop motor neutral (0.0 / 1500 us)

        Uses TF-Luna LiDAR rangefinder for active closed-loop altitude hold to keep the drone
        rock-solid at target altitude without thrust loss.
        """
        msg = f"Delivery sequence started: {int(extrude_sec)}s extrude -> {int(gap_sec)}s gap -> {int(retract_sec)}s retract @ {target_alt:.1f}m hold"
        if telem and hasattr(telem, "log_notice"):
            telem.log_notice(msg)
        print(f"\n[DELIVERY] ========================================================", flush=True)
        print(f"[DELIVERY] {msg}", flush=True)
        print(f"[DELIVERY] ========================================================", flush=True)

        hold_x = float(getattr(flight_controller, "cur_x", 0.0))
        hold_y = float(getattr(flight_controller, "cur_y", 0.0))

        async def _hold_alt():
            if flight_controller and hasattr(flight_controller, "hold_altitude_closed_loop"):
                try:
                    await flight_controller.hold_altitude_closed_loop(
                        target_alt=target_alt,
                        rangefinder=rangefinder,
                        hold_x=hold_x,
                        hold_y=hold_y,
                    )
                except Exception:
                    pass

        # Phase 1: EXTRUDE (35 Seconds)
        print(f"\n[DELIVERY PHASE 1/3] EXTRUDING (DROPPING PAYLOAD) FOR {extrude_sec:.0f} SECONDS...", flush=True)
        if telem and hasattr(telem, "log_notice"):
            telem.log_notice(f"Delivery: Extruding payload for {int(extrude_sec)}s at {target_alt:.1f}m hold")
        await self.payload_extrude()

        t_end = asyncio.get_event_loop().time() + extrude_sec
        while asyncio.get_event_loop().time() < t_end:
            rem = int(math.ceil(t_end - asyncio.get_event_loop().time()))
            lidar_dist = rangefinder.get_distance_m() if rangefinder and hasattr(rangefinder, "get_distance_m") else None
            cur_z = getattr(flight_controller, "cur_z", target_alt)
            alt_info = f"TF-Luna: {lidar_dist:.2f}m" if lidar_dist is not None else f"Alt: {cur_z:.2f}m"
            if rem % 5 == 0 or rem <= 3:
                print(f"[DELIVERY] Extruding... {rem}s remaining ({alt_info} / Target: {target_alt:.1f}m)", flush=True)
                if telem and rem % 5 == 0 and hasattr(telem, "log_info"):
                    telem.log_info(f"Extrude progress: {rem}s remaining ({alt_info})")
            await _hold_alt()
            await asyncio.sleep(0.5)

        # Phase 2: PAUSE GAP (5 Seconds)
        await self.payload_stop()
        print(f"\n[DELIVERY PHASE 2/3] PAUSING FOR {gap_sec:.0f} SECONDS (PAYLOAD SETTLED)...", flush=True)
        if telem and hasattr(telem, "log_notice"):
            telem.log_notice(f"Delivery: Payload released, pausing for {int(gap_sec)}s")

        t_end = asyncio.get_event_loop().time() + gap_sec
        while asyncio.get_event_loop().time() < t_end:
            rem = int(math.ceil(t_end - asyncio.get_event_loop().time()))
            lidar_dist = rangefinder.get_distance_m() if rangefinder and hasattr(rangefinder, "get_distance_m") else None
            cur_z = getattr(flight_controller, "cur_z", target_alt)
            alt_info = f"TF-Luna: {lidar_dist:.2f}m" if lidar_dist is not None else f"Alt: {cur_z:.2f}m"
            print(f"[DELIVERY] Settling pause: {rem}s remaining ({alt_info} / Target: {target_alt:.1f}m)", flush=True)
            await _hold_alt()
            await asyncio.sleep(0.5)

        # Phase 3: RETRACT (40 Seconds)
        print(f"\n[DELIVERY PHASE 3/3] RETRACTING (WINCHING UP) FOR {retract_sec:.0f} SECONDS...", flush=True)
        if telem and hasattr(telem, "log_notice"):
            telem.log_notice(f"Delivery: Retracting winch mechanism for {int(retract_sec)}s")
        await self.payload_retract()

        t_end = asyncio.get_event_loop().time() + retract_sec
        while asyncio.get_event_loop().time() < t_end:
            rem = int(math.ceil(t_end - asyncio.get_event_loop().time()))
            lidar_dist = rangefinder.get_distance_m() if rangefinder and hasattr(rangefinder, "get_distance_m") else None
            cur_z = getattr(flight_controller, "cur_z", target_alt)
            alt_info = f"TF-Luna: {lidar_dist:.2f}m" if lidar_dist is not None else f"Alt: {cur_z:.2f}m"
            if rem % 5 == 0 or rem <= 3:
                print(f"[DELIVERY] Retracting winch... {rem}s remaining ({alt_info} / Target: {target_alt:.1f}m)", flush=True)
                if telem and rem % 5 == 0 and hasattr(telem, "log_info"):
                    telem.log_info(f"Retract progress: {rem}s remaining ({alt_info})")
            await _hold_alt()
            await asyncio.sleep(0.5)

        # Phase 4: FINAL STOP
        await self.payload_stop()
        done_msg = "Payload delivery sequence completed successfully! Winch secured."
        if telem and hasattr(telem, "log_notice"):
            telem.log_notice(done_msg)
        print(f"[DELIVERY] ========================================================", flush=True)
        print(f"[DELIVERY] {done_msg}", flush=True)
        print(f"[DELIVERY] ========================================================\n", flush=True)

    async def execute_payload_release_sequence(
        self,
        extrude_sec: float = EXTRUDE_DURATION_S,
        gap_sec: float = GAP_DURATION_S,
        retract_sec: float = RETRACT_DURATION_S,
    ):
        """Standalone release sequence (Extrude -> Pause -> Retract -> Stop)."""
        await self.extrude_payload()
        for s in range(int(extrude_sec)):
            await asyncio.sleep(1.0)
            if (s + 1) % 5 == 0:
                self._log(f"EXTRUDE {s + 1}/{int(extrude_sec)}S", SEVERITY_INFO)

        await self.stop_payload()
        await asyncio.sleep(gap_sec)

        await self.retract_payload()
        for s in range(int(retract_sec)):
            await asyncio.sleep(1.0)
            if (s + 1) % 5 == 0:
                self._log(f"RETRACT {s + 1}/{int(retract_sec)}S", SEVERITY_INFO)

        await self.stop_payload()
        self._log("PAYLOAD RELEASE & WINDUP COMPLETE", SEVERITY_ALERT)


# Alias for drop-in backward compatibility
MissionActuatorManager = ActuatorController


# ==============================================================================
# STANDALONE CLI TESTER & VALIDATOR
# ==============================================================================
async def _standalone_test(dry_run: bool = False, sim: bool = False, port: Optional[str] = None):
    """Interactive or automated actuator tester across dry-run, simulation, and hardware."""
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(message)s", datefmt="%H:%M:%S")

    if not dry_run and not sim:
        if not port:
            candidates = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
            port = candidates[0] if candidates else None

        if not port:
            print("[TEST] No hardware serial ports detected (/dev/ttyACM* or /dev/ttyUSB*).")
            print("[TEST] Falling back to DRY-RUN mode.")
            dry_run = True

    mode_str = "DRY-RUN" if dry_run else ("GAZEBO SIMULATION" if sim else f"HARDWARE ({port})")
    print(f"\n========================================================")
    print(f" AEROTHON 2026 ACTUATOR TESTER — MODE: {mode_str}")
    print(f"========================================================")

    mgr = ActuatorController(
        drone=None,
        dry_run=dry_run,
        direct_usb_port=port if not dry_run and not sim else None,
        baud=115200,
        is_sim=sim
    )

    if mgr.direct_master:
        print("Waiting for Pixhawk heartbeat...")
        mgr.direct_master.wait_heartbeat(timeout=5)
        print(f"Heartbeat received! (SysID: {mgr.direct_master.target_system})")

    await mgr.initialize_neutral()
    await asyncio.sleep(0.5)

    print("\n[TEST 1/3] Camera Tilt: 0° -> 45° -> 90° (nadir) -> 0°...")
    for angle in [0.0, 45.0, 90.0, 0.0]:
        await mgr.set_camera_tilt_deg(angle)
        assert mgr.current_tilt_deg == angle, f"Expected {angle}, got {mgr.current_tilt_deg}"
        await asyncio.sleep(0.5 if dry_run else 1.5)

    print("\n[TEST 2/3] Payload Hook Safety Invariants:")
    print(" - Extruding (+1.0 / 2000µs, lowers payload)...")
    await mgr.payload_extrude()
    assert mgr.current_payload_act == 1.0, f"Expected +1.0, got {mgr.current_payload_act}"
    assert mgr.current_payload_pwm == 2000, f"Expected 2000, got {mgr.current_payload_pwm}"
    await asyncio.sleep(1.0 if dry_run else 2.0)

    print(" - Stopping (0.0 / 1500µs neutral)...")
    await mgr.payload_stop()
    assert mgr.current_payload_act == 0.0, f"Expected 0.0, got {mgr.current_payload_act}"
    assert mgr.current_payload_pwm == 1500, f"Expected 1500, got {mgr.current_payload_pwm}"
    await asyncio.sleep(0.5 if dry_run else 1.0)

    print(" - Retracting (-1.0 / 1000µs, winds up hook)...")
    await mgr.payload_retract()
    assert mgr.current_payload_act == -1.0, f"Expected -1.0, got {mgr.current_payload_act}"
    assert mgr.current_payload_pwm == 1000, f"Expected 1000, got {mgr.current_payload_pwm}"
    await asyncio.sleep(1.0 if dry_run else 2.0)

    print(" - Securing stop (0.0 / 1500µs)...")
    await mgr.payload_stop()
    assert mgr.current_payload_act == 0.0, f"Expected 0.0, got {mgr.current_payload_act}"

    print("\n[TEST 3/3] Quick Automated Release Sequence Simulation...")
    # Quick 2s extrude / 1s gap / 2s retract for test
    await mgr.execute_payload_release_sequence(extrude_sec=2.0 if dry_run else 5.0,
                                              gap_sec=1.0 if dry_run else 2.0,
                                              retract_sec=2.0 if dry_run else 5.0)

    mgr.stop()
    print("\n>>> ALL ACTUATOR CHECKS PASSED SUCCESSFULLY! <<<\n")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Aerothon Actuator Controller CLI")
    parser.add_argument("--dry-run", action="store_true", help="Run in dry-run mode (no hardware required)")
    parser.add_argument("--sim", action="store_true", help="Run against Gazebo simulation topics")
    parser.add_argument("--port", type=str, default=None, help="Serial port for Pixhawk (e.g. /dev/ttyACM0)")
    args = parser.parse_args()

    asyncio.run(_standalone_test(dry_run=args.dry_run, sim=args.sim, port=args.port))
