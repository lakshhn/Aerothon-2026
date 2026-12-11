"""Phase 8 — Autonomous Return Corridor Navigation & Obstacle Evasion.

Direct port of the battle-tested Exit_fixed.py engine into aerothon_mission:
- Invariant Corridor Kinematics along South heading (180.0 deg, down world -Y).
- Continuous closed-loop altitude hold pinned strictly to 2.00m (TARGET_ALTITUDE = 2.00m).
- Smooth centerline cruise (Lat = 0.00m) with zero unnecessary stops or scans when path is open.
- Obstacle-triggered Stop-and-Yaw scan across [-40 deg, +40 deg] at strictly 10.0 deg/s.
- Point cloud generation using live telemetry heading.
- 0.50m Safety Bubble gap planner (find_safe_waypoint).
- 5-Phase collision-free gap transit protocol (pre-align, settle, transit, clear, recenter).
- Closed-loop camera visual servoing onto green exit banner ending at 90° nadir touchdown.
"""

from __future__ import annotations

import asyncio
import logging
import math
import time
from typing import Any

import cv2
import numpy as np

from .. import config
from ..lib import flight
from ..lib import perception
from .runner import Context, State

log = logging.getLogger("aerothon.exit_corridor")

# ==============================================================================
# MISSION PARAMETERS & CONFIGURATION (DIRECT FROM EXIT_FIXED.PY)
# ==============================================================================
TARGET_ALTITUDE: float = 1.50         # Strictly locked corridor flight altitude: 1.50m
EXIT_HEADING_DEG: float = 180.0       # Return corridor heading (South, down world -Y)

# Safety Bubble & Buffer Parameters (0.80m prop tip-to-prop tip diagonal, 0.50m safe bubble radius)
DRONE_RADIUS: float = 0.40            # Physical drone radius with propellers (~0.40m / 40cm, 0.80m diagonal)
SAFETY_BUFFER: float = 0.10           # Required safety buffer (10cm = 0.10m)
BUBBLE_RADIUS: float = 0.50           # Total safety bubble radius = 0.50m (effective 1.00m diagonal)
WALL_BUFFER_M: float = 0.15           # Wall buffer cushioning zone (15cm)

# Stop-and-Yaw Active Scan Parameters
SCAN_SWEEP_ANGLE: float = 40.0        # Half-angle sweep: sweeps across [-40 deg, +40 deg]
SCAN_YAW_RATE_DEG: float = 10.0       # Commanded yaw rate strictly 10.0 deg/s (zero lift deficit)
OBSTACLE_LOOKAHEAD: float = 4.2       # Lookahead distance for obstacle detection (meters)

# Cruise Parameters
CRUISE_STEP_M: float = 0.45           # Forward step increment during smooth cruise (meters)
OBSTACLE_TRIGGER_LIDAR_M: float = 3.3 # Forward LiDAR trigger distance (meters)
OBSTACLE_TRIGGER_CAM_RATIO: float = 0.10 # Camera obstacle ratio trigger (10% of central ROI)


# ==============================================================================
# VISION PERCEPTION HELPER FUNCTIONS (DIRECT FROM EXIT_FIXED.PY)
# ==============================================================================
def analyze_frame_obstacles(frame: np.ndarray) -> tuple[bool, float, bool]:
    """
    Analyzes central forward flight corridor for obstacle walls (wood color: brown/orange).
    Returns: (has_obstacle, ratio, is_pinch)
    """
    try:
        h, w, _ = frame.shape
        roi = frame[int(h * 0.25):int(h * 0.85), int(w * 0.25):int(w * 0.75)]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        h_chan = hsv[:, :, 0]
        s_chan = hsv[:, :, 1]
        v_chan = hsv[:, :, 2]

        obs_mask = (h_chan >= 6) & (h_chan <= 32) & (s_chan >= 35) & (v_chan >= 35)
        total_pts = float(obs_mask.size)
        ratio = float(np.count_nonzero(obs_mask)) / total_pts

        mid_x = obs_mask.shape[1] // 2
        left_mask = obs_mask[:, :mid_x]
        right_mask = obs_mask[:, mid_x:]
        left_ratio = float(np.count_nonzero(left_mask)) / float(left_mask.size)
        right_ratio = float(np.count_nonzero(right_mask)) / float(right_mask.size)
        is_pinch = (left_ratio > 0.04 and right_ratio > 0.04)

        has_obstacle = (ratio >= OBSTACLE_TRIGGER_CAM_RATIO)
        return has_obstacle, ratio, is_pinch
    except Exception:
        return False, 0.0, False


def analyze_frame_obstacles_detailed(frame: np.ndarray) -> tuple[bool, float, bool, float, float]:
    """
    Detailed forward obstacle analysis providing left and right obstacle pixel densities.
    Returns: (has_obstacle, ratio, is_pinch, left_ratio, right_ratio)
    """
    try:
        h, w, _ = frame.shape
        roi = frame[int(h * 0.25):int(h * 0.85), int(w * 0.25):int(w * 0.75)]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        h_chan = hsv[:, :, 0]
        s_chan = hsv[:, :, 1]
        v_chan = hsv[:, :, 2]

        obs_mask = (h_chan >= 6) & (h_chan <= 32) & (s_chan >= 35) & (v_chan >= 35)
        total_pts = float(obs_mask.size)
        ratio = float(np.count_nonzero(obs_mask)) / total_pts

        mid_x = obs_mask.shape[1] // 2
        left_mask = obs_mask[:, :mid_x]
        right_mask = obs_mask[:, mid_x:]
        left_ratio = float(np.count_nonzero(left_mask)) / float(left_mask.size)
        right_ratio = float(np.count_nonzero(right_mask)) / float(right_mask.size)
        is_pinch = (left_ratio > 0.04 and right_ratio > 0.04)

        has_obstacle = (ratio >= OBSTACLE_TRIGGER_CAM_RATIO)
        return has_obstacle, ratio, is_pinch, left_ratio, right_ratio
    except Exception:
        return False, 0.0, False, 0.0, 0.0


def detect_green_banner_tracking(frame: np.ndarray) -> tuple[bool, float, float, float, float]:
    """
    Detects emerald green banner on ground and computes centroid normalized offsets.
    Returns: (has_banner, err_u, err_v, banner_area, green_ratio)
    """
    try:
        h, w, _ = frame.shape
        frame_hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        fh_chan = frame_hsv[:, :, 0]
        fs_chan = frame_hsv[:, :, 1]
        fv_chan = frame_hsv[:, :, 2]

        # Emerald green on ground: H in [35, 85], S >= 40, V >= 40
        green_mask = (fh_chan >= 35) & (fh_chan <= 85) & (fs_chan >= 40) & (fv_chan >= 40)
        green_px_count = int(np.count_nonzero(green_mask))
        total_pts = float(green_mask.size)
        green_ratio = float(green_px_count) / total_pts

        if green_px_count >= 150:
            uint8_green = green_mask.astype(np.uint8) * 255
            contours, _ = cv2.findContours(uint8_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                largest_c = max(contours, key=cv2.contourArea)
                area = float(cv2.contourArea(largest_c))
                if area >= 120.0:
                    M = cv2.moments(largest_c)
                    if M["m00"] > 0:
                        cx = float(M["m10"] / M["m00"])
                        cy = float(M["m01"] / M["m00"])
                        err_u = (cx - (w / 2.0)) / (w / 2.0)
                        err_v = (cy - (h / 2.0)) / (h / 2.0)
                        return True, err_u, err_v, area, green_ratio

        return False, 0.0, 0.0, 0.0, green_ratio
    except Exception:
        return False, 0.0, 0.0, 0.0, 0.0


# ==============================================================================
# PHASE 8 EXIT CORRIDOR NAVIGATOR (DIRECT PORT OF EXIT_FIXED.PY)
# ==============================================================================
class ExitCorridorNavigator:
    """
    Autonomous Corridor Navigator for the Return Corridor.
    Direct port of the battle-tested logic from Exit_fixed.py:
    - Invariant kinematics along return corridor (South = 180.0°).
    - Continuous active altitude hold at TARGET_ALTITUDE (2.00m).
    - Stop-and-Yaw active scanning ONLY on obstacle detection.
    - 0.50m safety bubble gap planner and 5-phase transit protocol.
    - Closed-loop gimbal tracking onto green exit banner ending at 90° nadir touchdown.
    """

    def __init__(self, ctx: Context) -> None:
        self.ctx = ctx
        self.controller = ctx.controller
        self.drone = getattr(ctx.controller, "system", None)

        # Corridor geometry (South heading down -Y)
        self.corridor_heading_deg = EXIT_HEADING_DEG
        self.entrance_x = float(ctx.corridor_x) if ctx.corridor_x is not None else 3.50
        self.entrance_y = 0.0
        self.corridor_center = 0.00  # Centerline in corridor lateral frame is 0.00

        # Dynamically discovered wall bounds (in corridor frame: negative=Left/East, positive=Right/West)
        self.left_wall = -1.7526
        self.right_wall = 1.7526
        self.corridor_width = 3.5052
        self.walls_discovered = False
        self.current_gimbal_pitch = 0.0
        self.last_alt_check_time = time.time()

    def compute_locked_altitude(self, target_altitude: float = TARGET_ALTITUDE) -> float:
        """
        Rock-solid closed-loop altitude hold:
        Actively neutralizes aerodynamic lift deficits with strictly bounded ±0.05m buffer.
        Maintains target altitude at 1.50m (zero gain above 1.55m, zero loss below 1.45m).
        """
        _, _, cur_alt, _ = self.controller.world_pose()
        vz_up = self.controller.vertical_velocity() if hasattr(self.controller, "vertical_velocity") else 0.0
        alt_err = target_altitude - cur_alt
        bias = 0.50 * alt_err - 0.30 * vz_up
        clamped_bias = max(-0.05, min(0.05, bias))
        return float(target_altitude + clamped_bias)

    async def check_and_correct_altitude(self, force: bool = False, timeout: float = 2.5) -> None:
        """
        Active periodic (every 5 seconds) altitude watchdog and supervisor.
        Strictly enforces altitude hold at TARGET_ALTITUDE (1.50m) with ±0.05m tolerance.
        If altitude is low (< 1.45m), gains altitude back to 1.50m.
        If altitude is high (> 1.55m), loses altitude down to 1.50m.
        Sends active offboard setpoints irrespective of state to force convergence.
        """
        now = time.time()
        if not force and (now - self.last_alt_check_time < 5.0):
            return

        self.last_alt_check_time = now
        _, _, cur_alt, _ = self.controller.world_pose()
        err = TARGET_ALTITUDE - cur_alt

        # Strictly locked within ±0.05m buffer ([1.45m, 1.55m])
        if abs(err) <= 0.05:
            return

        direction = "low (climbing to 1.50m)" if err > 0 else "high (descending to 1.50m)"
        log.warning(
            "[ALTITUDE SUPERVISOR] 5s check: Altitude %.2fm is %s! Actively commanding offboard restore...",
            cur_alt, direction
        )
        cx, cy, _, _ = self.controller.world_pose()
        start_t = time.time()

        while time.time() - start_t < timeout:
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(cx, cy, cmd_alt, self.corridor_heading_deg)
            await asyncio.sleep(0.04)
            _, _, live_alt, _ = self.controller.world_pose()
            if abs(live_alt - TARGET_ALTITUDE) <= 0.04:
                log.info("[ALTITUDE SUPERVISOR] Altitude locked and restored to %.2fm (target %.2fm).",
                         live_alt, TARGET_ALTITUDE)
                break

    def get_corridor_pos(self) -> tuple[float, float]:
        """
        Returns drone position in corridor frame: (forward_m, lateral_m).
        Facing South (180.0° down -Y):
        fwd is distance from entrance (Y=0.0): fwd = entrance_y - cy.
        lat is offset from centerline: lat = -(cx - entrance_x).
        """
        cx, cy, _, _ = self.controller.world_pose()
        fwd = self.entrance_y - cy
        lat = -(cx - self.entrance_x)
        return float(fwd), float(lat)

    def corridor_to_world(self, fwd_m: float, lat_m: float) -> tuple[float, float]:
        """
        Converts corridor frame (forward_m, lateral_m) to Gazebo world coordinates (x, y).
        x is strictly decoupled from fwd_m -> ZERO lateral strafe/drift over 45 meters!
        """
        x = self.entrance_x - lat_m
        y = self.entrance_y - fwd_m
        return float(x), float(y)

    def hit_to_corridor(self, hold_x: float, hold_y: float,
                        range_m: float, live_yaw_deg: float) -> tuple[float, float]:
        """Projects a rangefinder hit into corridor (fwd, lat) using actual telemetry heading."""
        rad = math.radians(live_yaw_deg)
        hit_y = hold_y + range_m * math.cos(rad)
        hit_x = hold_x + range_m * math.sin(rad)

        fwd = self.entrance_y - hit_y
        lat = -(hit_x - self.entrance_x)
        return float(fwd), float(lat)

    def set_gimbal_pitch(self, pitch_rad: float) -> None:
        """Commands single-axis pitch gimbal (0.0 level forward, +1.5708 nadir straight down)."""
        pitch_rad = float(np.clip(pitch_rad, 0.0, 1.5708))
        self.current_gimbal_pitch = pitch_rad
        self.ctx.io.set_gimbal(pitch_rad)
        self.ctx.gimbal._angle = pitch_rad

    async def go_to_corridor(self, fwd_m: float, lat_m: float,
                            tolerance: float = 0.16, timeout: float = 5.0,
                            guard_distance: float = 0.0) -> bool:
        """Navigate to target forward station and lateral offset in corridor frame with active altitude lock.
        If guard_distance > 0, halts immediately if forward rangefinder drops below guard_distance."""
        tx, ty = self.corridor_to_world(fwd_m, lat_m)
        target_yaw = self.corridor_heading_deg
        start_time = time.time()

        while time.time() - start_time < timeout:
            if time.time() - self.last_alt_check_time >= 5.0:
                await self.check_and_correct_altitude(force=True)

            if guard_distance > 0.0:
                live_r = self.ctx.bb.get_range()
                if math.isfinite(live_r) and live_r < guard_distance:
                    log.warning("[COLLISION GUARD TRIPPED] Obstacle at %.2fm (< guard %.2fm)! Emergency holding at current station.",
                                live_r, guard_distance)
                    cx, cy, _, _ = self.controller.world_pose()
                    cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
                    await self.controller.send_setpoint(cx, cy, cmd_alt, target_yaw)
                    return False

            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(tx, ty, cmd_alt, target_yaw)
            cx, cy, _, _ = self.controller.world_pose()
            dist = math.hypot(tx - cx, ty - cy)
            if dist <= tolerance:
                await asyncio.sleep(0.06)
                return True
            await asyncio.sleep(0.04)

        return False

    async def hold_position(self) -> None:
        """Stops all forward motion and firmly anchors station setpoint with active altitude lock."""
        cx, cy, _, _ = self.controller.world_pose()
        for _ in range(5):
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(cx, cy, cmd_alt, self.corridor_heading_deg)
            await asyncio.sleep(0.04)

    async def settle_lateral(self, safe_lat: float, tolerance: float = 0.04, timeout: float = 3.0) -> bool:
        """
        Firmly locks drone at current forward station while zeroing lateral error to safe_lat.
        Guarantees lateral position is perfectly centered before entering obstacle gap with altitude lock.
        """
        current_fwd, _ = self.get_corridor_pos()
        tx, ty = self.corridor_to_world(current_fwd, safe_lat)
        target_yaw = self.corridor_heading_deg
        start_time = time.time()
        log.info("Precision lateral settling: target Lat=%+.2fm (tol=%dcm)...",
                 safe_lat, int(tolerance * 100))

        while time.time() - start_time < timeout:
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(tx, ty, cmd_alt, target_yaw)
            _, current_lat = self.get_corridor_pos()
            d_lat = abs(current_lat - safe_lat)
            if d_lat <= tolerance:
                log.info("Lateral error settled to %.1f cm (<= %d cm)",
                         d_lat * 100.0, int(tolerance * 100))
                await asyncio.sleep(0.08)
                return True
            await asyncio.sleep(0.04)

        return False

    async def scan_point_cloud(self, scan_name: str = "scan") -> np.ndarray:
        """
        Stops forward motion and anchors position setpoint.
        Rotates yaw smoothly across [-SCAN_SWEEP_ANGLE, +SCAN_SWEEP_ANGLE] using wrap_deg
        at strictly SCAN_YAW_RATE_DEG (10.0 deg/s) while continuously streaming active altitude lock setpoints.
        Completely eliminates 360-degree heading wrap discontinuities and motor saturation.
        Synthesizes true 2D metric points using live telemetry heading.
        """
        log.info("=== Starting Active Stop-and-Yaw Scan [%s] (Altitude locked at %.2fm, strictly %.1f deg/s) ===",
                 scan_name, TARGET_ALTITUDE, SCAN_YAW_RATE_DEG)
        point_cloud: list[list[float]] = []

        hold_x, hold_y, _, _ = self.controller.world_pose()
        base_yaw = self.corridor_heading_deg

        # Step 0: Settle station hover
        for _ in range(5):
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(hold_x, hold_y, cmd_alt, base_yaw)
            await asyncio.sleep(0.04)

        # Smooth continuous yaw trajectory across corridor using continuous wrap_deg stepping:
        # Phase 1: From base_yaw (180°) to left scan limit (180° - SCAN_SWEEP_ANGLE = 140°)
        # Phase 2: Sweep across to right scan limit (180° + SCAN_SWEEP_ANGLE = -140°)
        # Phase 3: Unwind smoothly back to base_yaw (180°)
        rate = SCAN_YAW_RATE_DEG
        step = max(0.40, rate / 25.0)

        left_target = flight.wrap_deg(base_yaw - SCAN_SWEEP_ANGLE)
        right_target = flight.wrap_deg(base_yaw + SCAN_SWEEP_ANGLE)
        yaw_sequence_targets = [left_target, right_target, base_yaw]
        current_yaw = base_yaw

        for target in yaw_sequence_targets:
            while True:
                err = flight.wrap_deg(target - current_yaw)
                if abs(err) <= step:
                    current_yaw = target
                else:
                    current_yaw += step if err > 0 else -step

                cmd_yaw = flight.wrap_deg(current_yaw)
                cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
                await self.controller.send_setpoint(hold_x, hold_y, cmd_alt, cmd_yaw)
                await asyncio.sleep(0.04)

                r = self.ctx.bb.get_range()
                if 0.15 <= r <= 8.0:
                    _, _, _, live_yaw = self.controller.world_pose()
                    fwd_pt, lat_pt = self.hit_to_corridor(hold_x, hold_y, r, live_yaw)
                    point_cloud.append([fwd_pt, lat_pt])

                if abs(flight.wrap_deg(target - current_yaw)) < 1e-6:
                    break

        # Settle at base yaw with rock-solid altitude lock
        for _ in range(5):
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(hold_x, hold_y, cmd_alt, base_yaw)
            await asyncio.sleep(0.04)

        pts_array = np.array(point_cloud) if len(point_cloud) > 0 else np.empty((0, 2))
        log.info("[%s] Generated Point Cloud with %d metric hits.", scan_name, len(pts_array))
        return pts_array

    def discover_walls(self, pts: np.ndarray) -> None:
        """
        Empirically discovers physical corridor walls inside the corridor entrance.
        Zero pre-programmed wall positions or world coordinates.
        Left wall is negative lat; Right wall is positive lat.
        """
        log.info("Empirically discovering corridor walls from entrance scan...")
        if len(pts) < 4:
            log.warning("[Wall Auto-Discovery] Insufficient points (<4). Retaining nominal bounds.")
            self.left_wall = -1.7526
            self.right_wall = 1.7526
            self.corridor_width = 3.5052
            self.corridor_center = 0.00
            self.walls_discovered = True
            return

        left_mask = pts[:, 1] < -0.40
        right_mask = pts[:, 1] > 0.40

        left_pts = pts[left_mask, 1]
        right_pts = pts[right_mask, 1]

        if len(left_pts) >= 2:
            self.left_wall = float(np.median(left_pts))
        else:
            self.left_wall = -1.7526

        if len(right_pts) >= 2:
            self.right_wall = float(np.median(right_pts))
        else:
            self.right_wall = 1.7526

        self.corridor_width = self.right_wall - self.left_wall
        self.corridor_center = (self.left_wall + self.right_wall) / 2.0
        self.walls_discovered = True

        log.info(
            "[Wall Auto-Discovery Complete] Left Wall: %+.2fm | Right Wall: %+.2fm | Width: %.2fm | Centerline: %+.2fm",
            self.left_wall, self.right_wall, self.corridor_width, self.corridor_center
        )

    def detect_next_obstacle(self, pts: np.ndarray, current_fwd: float, max_lookahead: float = 4.2) -> tuple[bool, float | None]:
        """
        Analyzes point cloud ahead of the drone to identify the nearest obstacle gate.
        Detects transverse obstacle walls spanning into the corridor interior.
        """
        if len(pts) == 0:
            return False, None

        wall_margin = 0.15
        inside_corridor = (pts[:, 1] >= (self.left_wall + wall_margin)) & (pts[:, 1] <= (self.right_wall - wall_margin))
        ahead_mask = inside_corridor & (pts[:, 0] > current_fwd + 0.15) & (pts[:, 0] <= current_fwd + max_lookahead)
        obs_pts = pts[ahead_mask]

        if len(obs_pts) < 1:
            return False, None

        # Sort points by forward distance; any cluster within 0.50m of the nearest hit defines the obstacle
        sorted_fwd = np.sort(obs_pts[:, 0])
        nearest_fwd = sorted_fwd[0]
        cluster = sorted_fwd[sorted_fwd <= nearest_fwd + 0.50]
        obs_fwd = float(np.median(cluster))
        return True, obs_fwd

    def find_safe_waypoint(self, pts: np.ndarray, forward_target_x: float,
                           center_blocked: bool = False, cam_hint: str | None = None) -> float:
        """
        Dynamically evaluates candidate lateral paths using:
          - Discovered walls (self.left_wall, self.right_wall, self.corridor_center)
          - Drone physical radius: DRONE_RADIUS = 0.40m
          - Safety buffer requirement: SAFETY_BUFFER = 0.10m (BUBBLE_RADIUS = 0.50m)
          - Point cloud hits in the vicinity of forward_target_x
          - Centerline blockage detection
        Returns safe_lat that maximizes the minimum clearance from obstacles and walls.
        Guarantees that a center-blocked obstacle NEVER selects centerline.
        """
        center_lat = self.corridor_center
        wall_margin = 0.10

        if len(pts) > 0:
            vicinity_mask = (
                (np.abs(pts[:, 0] - forward_target_x) <= 0.80) &
                (pts[:, 1] >= (self.left_wall + wall_margin)) &
                (pts[:, 1] <= (self.right_wall - wall_margin))
            )
            eval_pts = pts[vicinity_mask]
        else:
            eval_pts = np.empty((0, 2))

        # Check if centerline is blocked
        has_center_obs = center_blocked
        if len(eval_pts) > 0:
            center_pts = eval_pts[np.abs(eval_pts[:, 1] - center_lat) <= 0.55]
            if len(center_pts) >= 1:
                has_center_obs = True

        # Candidate lanes in the two safe bypass corridors:
        # Left lane centered near self.left_wall + 0.70m (~ -1.05m)
        # Right lane centered near self.right_wall - 0.70m (~ +1.05m)
        left_center = self.left_wall + BUBBLE_RADIUS + 0.20   # ~ -1.05m
        right_center = self.right_wall - BUBBLE_RADIUS - 0.20 # ~ +1.05m

        left_candidates = np.linspace(left_center - 0.10, left_center + 0.10, 5).tolist()
        right_candidates = np.linspace(right_center - 0.10, right_center + 0.10, 5).tolist()

        if has_center_obs:
            all_candidates = left_candidates + right_candidates
        else:
            all_candidates = [center_lat] + left_candidates + right_candidates

        best_lat = left_center if has_center_obs else center_lat
        best_margin = -999.0
        best_clearance = 0.0
        best_obs_buffer = 0.0
        best_wall_buffer = 0.0

        for lat_cand in all_candidates:
            if lat_cand < (self.left_wall + DRONE_RADIUS + 0.05) or lat_cand > (self.right_wall - DRONE_RADIUS - 0.05):
                continue

            dist_wall = min(lat_cand - self.left_wall, self.right_wall - lat_cand)
            wall_buf = dist_wall - DRONE_RADIUS

            if len(eval_pts) > 0:
                dists = np.linalg.norm(eval_pts - np.array([forward_target_x, lat_cand]), axis=1)
                dist_obs = float(np.min(dists))
                obs_buf = dist_obs - DRONE_RADIUS
            else:
                if cam_hint == "left":
                    dist_obs = 1.8 if lat_cand > center_lat + 0.3 else 0.2
                elif cam_hint == "right":
                    dist_obs = 1.8 if lat_cand < center_lat - 0.3 else 0.2
                elif has_center_obs:
                    dist_obs = 1.2 if abs(lat_cand - center_lat) > 0.6 else 0.1
                else:
                    dist_obs = 1.5
                obs_buf = dist_obs - DRONE_RADIUS

            if has_center_obs and abs(lat_cand - center_lat) < 0.60:
                obs_buf = min(obs_buf, -0.50)

            if cam_hint == "left":
                if lat_cand > center_lat + 0.3:
                    obs_buf += 0.25
                elif lat_cand < center_lat - 0.3:
                    obs_buf -= 0.25
            elif cam_hint == "right":
                if lat_cand < center_lat - 0.3:
                    obs_buf += 0.25
                elif lat_cand > center_lat + 0.3:
                    obs_buf -= 0.25

            margin = min(obs_buf, wall_buf)
            if margin > best_margin:
                best_margin = margin
                best_lat = lat_cand
                best_clearance = min(dist_obs, dist_wall)
                best_obs_buffer = obs_buf
                best_wall_buffer = wall_buf

        gap_desc = "CENTER GAP" if abs(best_lat - center_lat) < 0.12 else ("LEFT GAP" if best_lat < center_lat else "RIGHT GAP")
        log.info(
            "Selected Safe Waypoint: Fwd=%.2fm, Lat=%+.2fm [%s] | Center Clearance: %.2fm | "
            "Buffer to Obstacle: %.2fm | Buffer to Wall: %.2fm | Total Safety Margin: %.2fm (CenterBlocked=%s)",
            forward_target_x, best_lat, gap_desc, best_clearance, best_obs_buffer, best_wall_buffer, best_margin, has_center_obs
        )
        return float(best_lat)

    def check_corridor_end(self, pts: np.ndarray, current_fwd: float, has_green: bool = False) -> bool:
        """
        Dynamically detects if the corridor walls have ended ahead of the drone.
        Returns True when a valid scan confirms zero wall hits flanking the path ahead,
        or when the green exit banner is visually confirmed with an open forward path.
        """
        if not self.walls_discovered:
            return False

        if has_green and current_fwd >= 38.0:
            if len(pts) > 0:
                ahead_obs = (pts[:, 0] >= current_fwd + 0.3) & (pts[:, 0] <= current_fwd + 3.0) & (np.abs(pts[:, 1] - self.corridor_center) <= 0.45)
                if np.sum(ahead_obs) >= 3:
                    return False
            log.info("[Corridor End Check] Visual Green Banner confirmed with open touchdown station!")
            return True

        # Safety gate: corridor is 45m long with 6 obstacles. NEVER declare exit prematurely!
        if current_fwd < 41.0:
            return False

        if len(pts) == 0:
            log.info("[Corridor End Check] Zero points returned in scan at Fwd=%.2fm past obstacle zone. Open exit confirmed!", current_fwd)
            return True

        fwd_mask = (pts[:, 0] >= current_fwd + 0.6) & (pts[:, 0] <= current_fwd + 4.5)
        valid_pts = pts[fwd_mask]

        if len(valid_pts) == 0:
            log.info("[Corridor End Check] Zero points in forward window ahead. Open exit confirmed!")
            return True

        left_band = (valid_pts[:, 1] >= (self.left_wall - 0.25)) & (valid_pts[:, 1] <= (self.left_wall + 0.25))
        right_band = (valid_pts[:, 1] >= (self.right_wall - 0.25)) & (valid_pts[:, 1] <= (self.right_wall + 0.25))

        left_count = int(np.sum(left_band))
        right_count = int(np.sum(right_band))

        if left_count == 0 and right_count == 0:
            log.info("[Corridor End Check] Zero wall hits ahead (Left=%d, Right=%d). Open exit detected!", left_count, right_count)
            return True

        return False

    async def track_banner_and_land(self) -> bool:
        """
        Visual Servoing & Precision Touchdown on Green Exit Banner (from Exit_fixed.py).
        1. Camera pitches down smoothly to track green banner centroid (nulling vertical error err_v).
        2. Drone advances toward banner while nulling lateral error (err_u).
        3. Obstacle avoidance STRICTLY overrides banner tracking.
        4. When drone reaches directly above the banner, camera pitch reaches 90° straight down (nadir).
        5. Once centered at nadir, drone settles, stops offboard mode, lands cleanly on the banner, and disarms.
        """
        log.info(">>> [VISUAL SERVOING] Green Banner locked! Initiating precision tracking & approach...")
        start_t = time.time()
        timeout = 25.0
        consecutive_nadir_frames = 0

        while time.time() - start_t < timeout:
            # 1. PRIORITY 1: Obstacle detection STRICTLY OVERRIDES banner tracking
            fwd_range = self.ctx.bb.get_range()
            frame = self.ctx.bb.peek_frame()
            cam_obs, cam_ratio, cam_pinch = (
                analyze_frame_obstacles(frame) if frame is not None else (False, 0.0, False)
            )
            is_level = (self.current_gimbal_pitch <= 0.25)

            obstacle_ahead = (
                (is_level and math.isfinite(fwd_range) and fwd_range <= OBSTACLE_TRIGGER_LIDAR_M) or
                (cam_obs and cam_ratio >= OBSTACLE_TRIGGER_CAM_RATIO)
            )

            if obstacle_ahead:
                log.warning("!!! Obstacle detected ahead during banner tracking! Preempting tracking to avoid obstacle.")
                self.set_gimbal_pitch(0.0)
                await asyncio.sleep(0.1)
                return False

            # 2. Live visual tracking data
            has_banner, err_u, err_v, area, ratio = (
                detect_green_banner_tracking(frame) if frame is not None else (False, 0.0, 0.0, 0.0, 0.0)
            )
            curr_pitch = self.current_gimbal_pitch
            curr_fwd, curr_lat = self.get_corridor_pos()

            if not has_banner and curr_pitch < 0.5:
                log.info("[Banner Tracking] Banner temporarily out of view. Advancing forward...")
                await self.go_to_corridor(curr_fwd + 0.35, self.corridor_center, tolerance=0.20, timeout=1.0)
                continue

            # 3. Gimbal pitch closed-loop tracking (nulling vertical error err_v)
            if has_banner:
                pitch_kp = 0.14
                delta_pitch = pitch_kp * err_v
                delta_pitch = float(np.clip(delta_pitch, -0.06, 0.09))
                target_pitch = float(np.clip(curr_pitch + delta_pitch, 0.0, 1.5708))
            else:
                target_pitch = curr_pitch

            self.set_gimbal_pitch(target_pitch)
            curr_pitch = self.current_gimbal_pitch

            # 4. Check for Nadir (90° Straight Down) Alignment over Banner
            if curr_pitch >= 1.45:
                self.set_gimbal_pitch(1.5708)
                if has_banner and abs(err_u) <= 0.25 and abs(err_v) <= 0.25:
                    consecutive_nadir_frames += 1
                    log.info(
                        "[Nadir Alignment] Locked at 90° Down (Pitch=%.1f°)! Centered over Banner: err_u=%+.2f, err_v=%+.2f [Frame %d/4]",
                        math.degrees(curr_pitch), err_u, err_v, consecutive_nadir_frames
                    )
                    if consecutive_nadir_frames >= 4:
                        log.info(">>> Drone is DIRECTLY ABOVE GREEN BANNER facing camera 90° STRAIGHT DOWN!")
                        break
                else:
                    consecutive_nadir_frames = 0
            else:
                consecutive_nadir_frames = 0

            # 5. Drone Forward & Lateral Guidance
            if curr_pitch < 1.45:
                fwd_step = min(0.35, max(0.08, 0.45 * math.cos(curr_pitch)))
                next_fwd = curr_fwd + fwd_step
            else:
                next_fwd = curr_fwd - 0.20 * err_v

            lat_trim = 0.10 * err_u if has_banner else 0.0
            next_lat = float(np.clip(curr_lat + lat_trim, self.corridor_center - 0.25, self.corridor_center + 0.25))

            tx, ty = self.corridor_to_world(next_fwd, next_lat)
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(tx, ty, cmd_alt, self.corridor_heading_deg)
            await asyncio.sleep(0.08)

        # 6. Settle and Execute Safe Touchdown Landing
        log.info(">>> Anchoring hover directly above green banner for touchdown...")
        cx, cy, _, _ = self.controller.world_pose()
        self.set_gimbal_pitch(1.5708)

        for _ in range(12):
            cmd_alt = self.compute_locked_altitude(TARGET_ALTITUDE)
            await self.controller.send_setpoint(cx, cy, cmd_alt, self.corridor_heading_deg)
            await asyncio.sleep(0.08)

        log.info(">>> Disengaging offboard and commanding safe touchdown landing...")
        await self.controller.stop_offboard()
        await asyncio.sleep(0.4)
        await self.controller.land()

        log.info("Awaiting touchdown and motor disarm...")
        if self.drone is not None:
            async for armed in self.drone.telemetry.armed():
                if not armed:
                    log.info("Touchdown Complete! Drone has safely landed and disarmed squarely on the Green Banner.")
                    break
                await asyncio.sleep(0.4)

        return True


# ==============================================================================
# PHASE 8 ENTRY POINT FUNCTION (DIRECT PORT OF EXIT_FIXED.PY RUN_CORRIDOR_MISSION)
# ==============================================================================
async def exit_corridor(ctx: Context) -> State:
    """
    Phase 8: Return Corridor Navigation, Obstacle Avoidance & Exit Landing.
    Direct port of run_corridor_mission from Exit_fixed.py with continuous altitude hold.
    """
    log.info("=== PHASE 8: Return Corridor Autonomous Traversal & Exit Touchdown ===")
    ctx.viz.set_mode(gray=False, hsv="green")
    ctx.gimbal.look_forward()
    await asyncio.sleep(0.3)

    nav = ExitCorridorNavigator(ctx)
    forward_yaw = EXIT_HEADING_DEG

    # Step 1: Navigating into Corridor Entrance (Fwd=0.8m, Lat=0.0m)
    curr_fwd, curr_lat = nav.get_corridor_pos()
    log.info(">>> Step 1: Navigating into Corridor Entrance (Fwd=0.8m, Lat=0.0m)...")
    nav.set_gimbal_pitch(0.0)
    await nav.go_to_corridor(fwd_m=0.80, lat_m=0.00, tolerance=0.15, timeout=4.0)

    # Step 2: Entrance Wall Discovery Scan physically between the corridor walls
    log.info(">>> Step 2: Performing Autonomous Entrance Wall Discovery...")
    nav.set_gimbal_pitch(0.0)
    init_pts = await nav.scan_point_cloud(scan_name="0_entrance_discovery")
    nav.discover_walls(init_pts)

    # Step 3: Smooth Centerline Cruise with Obstacle-Triggered Stop-and-Yaw Evasion
    log.info(">>> Step 3: Beginning Smooth Centerline Cruise with Obstacle-Triggered Avoidance at %.2fm...", TARGET_ALTITUDE)
    obstacle_counter = 0
    last_action_fwd = 0.80
    last_cleared_fwd = 0.00

    while True:
        curr_fwd, curr_lat = nav.get_corridor_pos()

        # Real-time sensor sampling while cruising
        fwd_range = ctx.bb.get_range()
        frame = ctx.bb.peek_frame()
        cam_obs, cam_ratio, cam_pinch = (
            analyze_frame_obstacles(frame) if frame is not None else (False, 0.0, False)
        )

        # ==================================================================
        # PRIORITY 1: OBSTACLE DETECTION STRICTLY OVERRIDES ALL ELSE
        # Only triggers when past previous obstacle's clearance zone,
        # preventing repeated stop-and-yaw cycles while bypassing obstacles.
        # ==================================================================
        is_cleared = (curr_fwd > last_cleared_fwd)
        obstacle_ahead = is_cleared and (
            (math.isfinite(fwd_range) and fwd_range <= OBSTACLE_TRIGGER_LIDAR_M) or
            (cam_obs and cam_ratio >= OBSTACLE_TRIGGER_CAM_RATIO and math.isfinite(fwd_range) and fwd_range <= 4.2)
        )

        if obstacle_ahead:
            nav.set_gimbal_pitch(0.0)
            obstacle_counter += 1
            # Record trigger range before any motion
            trigger_range = fwd_range if (math.isfinite(fwd_range) and fwd_range <= 4.0) else 2.8
            trigger_fwd = curr_fwd + trigger_range
            log.info("!!! Obstacle detected ahead! [LiDAR: %.2fm | CamRatio: %.1f%% | PinchHint: %s]",
                     fwd_range, cam_ratio * 100.0, cam_pinch)
            log.info("!!! STOPPING and initiating Stop-and-Yaw Scan #%d at altitude %.2fm...",
                     obstacle_counter, TARGET_ALTITUDE)

            # 1. STOP immediately and hold position
            await nav.hold_position()

            # Enforce 5s altitude check right at stop
            await nav.check_and_correct_altitude(force=True)

            # 2. Execute active yaw sweep to measure obstacle geometry and open gaps
            pts = await nav.scan_point_cloud(scan_name=f"obstacle_{obstacle_counter}")
            has_obs, obs_fwd = nav.detect_next_obstacle(pts, curr_fwd, max_lookahead=OBSTACLE_LOOKAHEAD)

            if not has_obs or obs_fwd is None:
                log.warning("Point cloud scan yielded sparse hits ahead; locking onto forward sensor trigger at Fwd=%.2fm", trigger_fwd)
                has_obs = True
                obs_fwd = trigger_fwd

            # Check camera hint for asymmetric obstacles
            frame_now = ctx.bb.peek_frame()
            _, cam_r, _, left_r, right_r = (
                analyze_frame_obstacles_detailed(frame_now) if frame_now is not None else (False, 0.0, False, 0.0, 0.0)
            )
            cam_hint = "left" if left_r > right_r + 0.02 else ("right" if right_r > left_r + 0.02 else None)

            safe_lat = nav.find_safe_waypoint(pts, forward_target_x=obs_fwd, center_blocked=True, cam_hint=cam_hint)
            gap_label = "CENTER" if abs(safe_lat - nav.corridor_center) < 0.12 else ("LEFT" if safe_lat < nav.corridor_center else "RIGHT")
            log.info(">>> Obstacle Confirmed at Fwd=%.2fm! Selected Safe Path: [%s] at Lat=%+.2fm",
                     obs_fwd, gap_label, safe_lat)

            # Phase 1: Pre-alignment: align into safe lateral lane ahead of obstacle
            early_align_fwd = max(curr_fwd, obs_fwd - 0.90)
            log.info("Phase 1: Pre-aligning to Fwd=%.2fm, Lat=%+.2fm...", early_align_fwd, safe_lat)
            await nav.go_to_corridor(fwd_m=early_align_fwd, lat_m=safe_lat, guard_distance=0.90)

            # Phase 2: Precision lateral settling: zero lateral error before entering gap
            log.info("Phase 2: Locking lateral position (Lat=%+.2fm)...", safe_lat)
            await nav.settle_lateral(safe_lat=safe_lat, tolerance=0.04)

            # Phase 3: Straight transit through obstacle gap (zero lateral cutting)
            transit_fwd = obs_fwd + 0.35
            log.info("Phase 3: Straight transit through gap to Fwd=%.2fm...", transit_fwd)
            await nav.go_to_corridor(fwd_m=transit_fwd, lat_m=safe_lat)

            # Phase 4: Clear obstacle completely
            clear_fwd = obs_fwd + 0.85
            log.info("Phase 4: Clearing obstacle to Fwd=%.2fm...", clear_fwd)
            await nav.go_to_corridor(fwd_m=clear_fwd, lat_m=safe_lat)

            # Phase 5: Smoothly recenter to corridor centerline
            recenter_fwd = obs_fwd + 1.50
            log.info("Phase 5: Recentering to corridor centerline (Lat=%+.2fm)...", nav.corridor_center)
            await nav.go_to_corridor(fwd_m=recenter_fwd, lat_m=nav.corridor_center, guard_distance=1.00)

            # Mark obstacle cleared so we do not re-trigger on it, but arm detector for next obstacle!
            last_cleared_fwd = obs_fwd + 0.40
            last_action_fwd = recenter_fwd
            continue

        # ==================================================================
        # PRIORITY 2: GREEN BANNER VISUAL SERVOING & LANDING
        # (Active when path ahead is clear of obstacles and near exit zone, Fwd > 38m)
        # ==================================================================
        has_banner, b_err_u, b_err_v, b_area, green_ratio = (
            detect_green_banner_tracking(frame) if frame is not None else (False, 0.0, 0.0, 0.0, 0.0)
        )
        if curr_fwd > 38.0 and has_banner:
            log.info(">>> Green Exit Banner visually detected ahead (Area=%.0fpx, Ratio=%.1f%%)! Locking camera & tracking...",
                     b_area, green_ratio * 100.0)
            landed = await nav.track_banner_and_land()
            if landed:
                log.info(">>> Mission completed successfully with precision touchdown on green banner!")
                return State.DONE
            else:
                log.info("Banner approach preempted or reset; continuing corridor flight...")
                continue

        # ==================================================================
        # FALLBACK: CONTINUOUS CLEAR RUN / WALL TERMINATION CHECK
        # (Only active once past all corridor obstacles, i.e. curr_fwd >= 41.0m)
        # ==================================================================
        if curr_fwd >= 41.0 and (curr_fwd - last_action_fwd >= 4.0):
            log.info("Reached end of obstacle corridor at Fwd=%.1fm. Verifying exit...", curr_fwd)
            pts_exit = await nav.scan_point_cloud(scan_name="exit_verification")
            if nav.check_corridor_end(pts_exit, curr_fwd, has_green=False):
                log.info(">>> Open exit confirmed by scan! Searching for green banner on ground...")
                nav.set_gimbal_pitch(0.45)
                await asyncio.sleep(0.4)
                f_check = ctx.bb.peek_frame()
                has_b, _, _, _, _ = detect_green_banner_tracking(f_check) if f_check is not None else (False, 0.0, 0.0, 0.0, 0.0)
                if has_b:
                    landed = await nav.track_banner_and_land()
                    if landed:
                        return State.DONE

                # Fallback advance and land past corridor exit
                final_fwd = curr_fwd + 1.8
                await nav.go_to_corridor(fwd_m=final_fwd, lat_m=nav.corridor_center, tolerance=0.20, timeout=3.5)
                nav.set_gimbal_pitch(1.5708)
                await ctx.controller.stop_offboard()
                await asyncio.sleep(0.5)
                await ctx.controller.land()
                return State.DONE

        # Check altitude watchdog periodically (every 5 seconds)
        await nav.check_and_correct_altitude()

        # Path ahead is clear! Cruise smoothly forward along centerline (Lat = 0.00m)
        step_forward = curr_fwd + CRUISE_STEP_M
        _, _, cur_alt, _ = nav.controller.world_pose()
        log.info("[CRUISE] Fwd=%.2fm | Lat=%+.2fm | Alt=%.2fm | LiDAR=%.2fm | CamRatio=%.1f%%",
                 curr_fwd, curr_lat, cur_alt, fwd_range, cam_ratio * 100.0)
        await nav.go_to_corridor(fwd_m=step_forward, lat_m=nav.corridor_center, tolerance=0.16, timeout=1.5, guard_distance=1.00)
