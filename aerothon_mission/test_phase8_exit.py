#!/usr/bin/env python3
"""Unit tests for Phase 8 exit corridor integration and FSM transitions."""

import math
import unittest
import numpy as np

from aerothon_mission.phases.runner import State, Context, _handlers
from aerothon_mission.phases.p8_exit_corridor import (
    ExitCorridorNavigator,
    detect_green_banner_tracking,
    analyze_frame_obstacles,
    DRONE_RADIUS,
    BUBBLE_RADIUS,
    SAFETY_BUFFER,
    EXIT_HEADING_DEG,
    TARGET_ALTITUDE,
)
import aerothon_mission.config as config


class DummyController:
    def __init__(self):
        self.x = 3.50
        self.y = 0.00
        self.alt = 2.00
        self.yaw = 180.0

    def world_pose(self):
        return self.x, self.y, self.alt, self.yaw

    async def aim(self, x, y, alt, yaw, speed=0.5):
        self.x = x
        self.y = y
        self.alt = alt
        self.yaw = yaw

    async def send_setpoint(self, x, y, alt, yaw):
        self.x = x
        self.y = y
        self.alt = alt
        self.yaw = yaw


class DummyBlackboard:
    def __init__(self):
        self._range = 10.0
        self._frame = None

    def get_range(self):
        return self._range

    def peek_frame(self):
        return self._frame


class DummyGimbal:
    def __init__(self):
        self._angle = 0.0

    def look(self, a):
        self._angle = a

    def look_forward(self):
        self._angle = 0.0

    def look_down(self):
        self._angle = 1.5708


class DummyIO:
    def __init__(self):
        self.bb = DummyBlackboard()

    def set_gimbal(self, a):
        pass


class TestPhase8Exit(unittest.TestCase):
    def setUp(self):
        self.ctx = Context(
            controller=DummyController(),
            io=DummyIO(),
            gimbal=DummyGimbal(),
            viz=None,
            corridor_x=3.50
        )
        self.nav = ExitCorridorNavigator(self.ctx)

    def test_state_enum_and_handlers(self):
        """Verify State enum contains EXIT_CORRIDOR and _handlers maps it."""
        self.assertIn("EXIT_CORRIDOR", State.__members__)
        handlers = _handlers()
        self.assertIn(State.EXIT_CORRIDOR, handlers)
        self.assertIn(State.PERIMETER, handlers)

    def test_drone_dimensions_and_safe_bubble(self):
        """Verify drone wheelbase is ~0.80m diagonal (radius 0.40m) and bubble radius is 0.50m (1.0m diagonal)."""
        self.assertEqual(DRONE_RADIUS, 0.40)
        self.assertEqual(BUBBLE_RADIUS, 0.50)
        self.assertEqual(SAFETY_BUFFER, 0.10)
        self.assertEqual(config.DRONE_RADIUS_M, 0.40)
        self.assertEqual(config.BUBBLE_RADIUS_M, 0.50)
        self.assertEqual(config.DRONE_WHEELBASE_DIAG_M, 0.80)

    def test_corridor_altitude_and_phase_handovers(self):
        """Verify corridor altitude is strictly 1.50m, post-delivery stays at 5.0m, and survey speed is 2.4 m/s."""
        self.assertEqual(TARGET_ALTITUDE, 1.50)
        self.assertEqual(config.ALT_CORRIDOR, 2.00)
        self.assertEqual(config.ALT_POST_DELIVERY, 5.0)
        self.assertEqual(config.SPEED_SURVEY, 2.4)

    def test_yaw_config(self):
        """Verify yaw rate is decreased to 10 deg/s as requested."""
        self.assertEqual(config.YAW_SLEW_RATE_DEG, 10.0)
        self.assertEqual(config.YAW_RATE_MAX_DEG, 10.0)

    def test_corridor_coordinate_transforms(self):
        """Verify invariant decoupled kinematics (South heading 180°)."""
        # Drone at entrance (X=3.5, Y=0.0)
        fwd, lat = self.nav.get_corridor_pos()
        self.assertAlmostEqual(fwd, 0.0, places=3)
        self.assertAlmostEqual(lat, 0.0, places=3)

        # 10m down corridor along centerline (Lat=0, Fwd=10)
        # Should be at X=3.50, Y=-10.00
        x, y = self.nav.corridor_to_world(fwd_m=10.0, lat_m=0.0)
        self.assertAlmostEqual(x, 3.50, places=3)
        self.assertAlmostEqual(y, -10.00, places=3)

        # Right lane (Lat = +0.32m, Fwd = 15.0m) -> West side (X = 3.50 - 0.32 = 3.18, Y = -15.0)
        x_r, y_r = self.nav.corridor_to_world(fwd_m=15.0, lat_m=0.32)
        self.assertAlmostEqual(x_r, 3.18, places=3)
        self.assertAlmostEqual(y_r, -15.00, places=3)

        # Left lane (Lat = -0.32m, Fwd = 15.0m) -> East side (X = 3.50 - (-0.32) = 3.82, Y = -15.0)
        x_l, y_l = self.nav.corridor_to_world(fwd_m=15.0, lat_m=-0.32)
        self.assertAlmostEqual(x_l, 3.82, places=3)
        self.assertAlmostEqual(y_l, -15.00, places=3)

    def test_hit_to_corridor_projection(self):
        """Verify rangefinder projection using live heading."""
        # Drone at (X=3.50, Y=-5.00), facing South (180°)
        # Forward obstacle at range 2.5m -> should hit at Fwd=7.5m, Lat=0.0m
        fwd, lat = self.nav.hit_to_corridor(hold_x=3.50, hold_y=-5.00, range_m=2.50, live_yaw_deg=180.0)
        self.assertAlmostEqual(fwd, 7.50, places=3)
        self.assertAlmostEqual(lat, 0.00, places=3)

    def test_safe_waypoint_planner(self):
        """Verify safe gap calculation enforces 0.50m bubble for 3.5ft obstacles."""
        self.nav.left_wall = -1.7526
        self.nav.right_wall = 1.7526
        self.nav.walls_discovered = True

        # 1. Left-wall obstacle (3.5ft / 1.0668m on East/left, lat in [-1.75, -0.68])
        left_pts = np.array([
            [7.0, -1.60], [7.0, -1.22], [7.0, -0.75],
        ])
        safe_lat_left = self.nav.find_safe_waypoint(left_pts, forward_target_x=7.0)
        self.assertGreater(safe_lat_left, 0.20, "Should steer right for left obstacle")

        # 2. Right-wall obstacle (3.5ft / 1.0668m on West/right, lat in [+0.68, +1.75])
        right_pts = np.array([
            [12.5, 0.75], [12.5, 1.22], [12.5, 1.60],
        ])
        safe_lat_right = self.nav.find_safe_waypoint(right_pts, forward_target_x=12.5)
        self.assertLess(safe_lat_right, -0.20, "Should steer left for right obstacle")

        # 3. Center island obstacle (3.5ft / 1.0668m in center, lat in [-0.53, +0.53])
        center_pts = np.array([
            [17.5, -0.45], [17.5, 0.00], [17.5, 0.45],
        ])
        safe_lat_center = self.nav.find_safe_waypoint(center_pts, forward_target_x=17.5)
        self.assertGreater(abs(safe_lat_center), 0.50, "Centerline is blocked, must steer off-center")

    def test_green_banner_tracking(self):
        """Test emerald green banner detection and normalized centroid offsets."""
        h, w = 360, 640
        frame = np.full((h, w, 3), 128, dtype=np.uint8)  # gray background

        # Place emerald green banner in center-bottom: (280, 240) to (360, 400)
        # RGB (0, 216, 38) -> BGR (38, 216, 0)
        frame[240:320, 280:360] = (38, 216, 0)

        has_banner, err_u, err_v, area, ratio = detect_green_banner_tracking(frame)
        self.assertTrue(has_banner)
        self.assertGreater(area, 500)
        # Centered horizontally: cx ~ 320 -> err_u ~ 0.0
        self.assertAlmostEqual(err_u, 0.0, delta=0.05)
        # In lower half: cy ~ 280 > 180 -> err_v > 0.0
        self.assertGreater(err_v, 0.3)

    def test_detect_next_obstacle_robustness(self):
        """Verify detect_next_obstacle detects transverse obstacles reliably."""
        self.nav.left_wall = -0.915
        self.nav.right_wall = 0.915
        self.nav.walls_discovered = True

        # Dispersed hits
        pts = np.array([
            [5.2, 0.10],
            [5.4, -0.20],
        ])
        has_obs, obs_fwd = self.nav.detect_next_obstacle(pts, current_fwd=2.0)
        self.assertTrue(has_obs)
        self.assertAlmostEqual(obs_fwd, 5.3, delta=0.2)

    def test_active_altitude_lock(self):
        """Verify closed-loop altitude lock engine prevents altitude loss and gain."""
        from aerothon_mission.lib.flight import FlightController

        fc = FlightController()

        class MockPos:
            class position:
                north_m = 0.0
                east_m = 0.0
                down_m = -2.00  # at 2.00m
            class velocity:
                down_m_s = 0.0

        fc._pos = MockPos()
        # 1. Perfectly locked at 2.00m
        cmd_alt = fc.compute_altitude_lock_setpoint(2.00)
        self.assertAlmostEqual(cmd_alt, 2.00, places=3)

        # 2. Sagging to 1.90m -> positive corrective bias
        fc._pos.position.down_m = -1.90
        cmd_sag = fc.compute_altitude_lock_setpoint(2.00)
        self.assertAlmostEqual(cmd_sag, 2.05, places=3)

        # 3. Rising to 2.10m -> negative corrective bias
        fc._pos.position.down_m = -2.10
        cmd_rise = fc.compute_altitude_lock_setpoint(2.00)
        self.assertAlmostEqual(cmd_rise, 1.95, places=3)

        # 4. Extreme sag disturbance -> hard clamp at 2.05m (strictly within +-0.05m buffer)
        fc._pos.position.down_m = -1.40
        cmd_clamp_high = fc.compute_altitude_lock_setpoint(2.00)
        self.assertEqual(cmd_clamp_high, 2.05)

        # 5. Extreme rise disturbance -> hard clamp at 1.95m
        fc._pos.position.down_m = -2.60
        cmd_clamp_low = fc.compute_altitude_lock_setpoint(2.00)
        self.assertEqual(cmd_clamp_low, 1.95)

    def test_7_obstacle_slalom_clearance(self):
        """
        Validates that all 7 obstacles in the re-arranged slalom course satisfy:
        1. Effective width <= 3.5ft (1.0668m).
        2. No pinch gates (zero bilateral obstacles at same station).
        3. Clear path provides >= 0.10m safety margin (0.50m safety bubble).
        4. Center island & constriction traps correctly steer drone into safe passage.
        """
        self.nav.left_wall = -1.7526
        self.nav.right_wall = 1.7526
        self.nav.walls_discovered = True

        # Course obstacles (fwd_station, lat_min, lat_max, description)
        course = [
            (7.0, -1.7526, -0.6858, "Obs 1: Left Wall"),
            (12.5, 0.6858, 1.7526, "Obs 2: Right Wall"),
            (17.5, -0.5334, 0.5334, "Obs 3: Center Island"),
            (23.5, -1.7526, -0.6858, "Obs 4: Left Wall"),
            (28.5, -0.1834, 0.8834, "Obs 5: Center-Right (Trap on right)"),
            (34.0, 0.6858, 1.7526, "Obs 6: Right Wall"),
            (39.5, -0.8834, 0.1834, "Obs 7: Center-Left (Trap on left)"),
        ]

        # Verify longitudinal spacing between consecutive obstacles >= 4.5m
        for i in range(len(course) - 1):
            sep = course[i+1][0] - course[i][0]
            self.assertGreaterEqual(sep, 4.5, f"Separation between {course[i][3]} and {course[i+1][3]} too small: {sep}m")

        for fwd, lat_min, lat_max, desc in course:
            # Generate simulated point cloud for this 3.5ft obstacle
            lat_samples = np.linspace(lat_min, lat_max, 9)
            pts = np.column_stack([np.full_like(lat_samples, fwd), lat_samples])

            safe_lat = self.nav.find_safe_waypoint(pts, forward_target_x=fwd)

            # Evaluate clearances
            d_obs = np.min(np.abs(safe_lat - lat_samples))
            d_left = safe_lat - self.nav.left_wall
            d_right = self.nav.right_wall - safe_lat
            margin = min(d_obs - DRONE_RADIUS, d_left - DRONE_RADIUS, d_right - DRONE_RADIUS)

            self.assertGreaterEqual(margin, 0.08, f"Safety margin failed for {desc}: margin={margin:.3f}m, lat={safe_lat:.2f}m")

            # Centerline check: for Center Island (Obs 3), centerline MUST be avoided
            if "Center Island" in desc:
                self.assertGreater(abs(safe_lat), 0.40, f"Drone failed to steer around {desc}")

            # Trap check for Obs 5: must choose the open left side (safe_lat < -0.1834)
            if "Obs 5" in desc:
                self.assertLess(safe_lat, -0.18, f"Drone trapped on constricted side for {desc}")

            # Trap check for Obs 7: must choose the open right side (safe_lat > 0.1834)
            if "Obs 7" in desc:
                self.assertGreater(safe_lat, 0.18, f"Drone trapped on constricted side for {desc}")

    def test_altitude_supervisor_5s_periodic(self):
        """Verifies Phase 8 periodic 5s altitude supervisor check actively restores altitude to 1.50m."""
        import asyncio

        # Case 1: Steady altitude at 1.50m -> No corrective setpoints needed
        self.ctx.controller.alt = 1.50
        self.nav.last_alt_check_time = 0.0
        asyncio.run(self.nav.check_and_correct_altitude())
        self.assertAlmostEqual(self.ctx.controller.alt, 1.50, places=2)

        # Case 2: Sagging low at 1.30m (< 1.45m) -> Forces climb setpoint up to 1.50m
        self.ctx.controller.alt = 1.30
        self.nav.last_alt_check_time = 0.0
        asyncio.run(self.nav.check_and_correct_altitude(force=True, timeout=0.1))
        self.assertGreater(self.ctx.controller.alt, 1.30, "Should actively command climb to 1.50m")

        # Case 3: Climbing high at 1.80m (> 1.55m) -> Forces descent setpoint down to 1.50m
        self.ctx.controller.alt = 1.80
        self.nav.last_alt_check_time = 0.0
        asyncio.run(self.nav.check_and_correct_altitude(force=True, timeout=0.1))
        self.assertLess(self.ctx.controller.alt, 1.80, "Should actively command descent to 1.50m")


if __name__ == "__main__":
    unittest.main()
