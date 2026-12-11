"""Single source of truth for every tunable in the mission.

Deliberately holds **no arena feature coordinates**. The rules hand the team exactly
one thing: the delivery-zone corners — so those are the only world positions here. The
drone *detects/derives* everything else (the start QR, the entrance banner / corridor,
the red zone, the delivery boards, the exit banner) with the camera at run time. The
only other position is ``SPAWN_*``: that is the aircraft's *own* origin (where MAVSDK's
local-NED frame is anchored), intrinsic to the drone, not knowledge about the arena.

Everything else below is camera/flight/perception tuning — no magic numbers in the
behaviour code.
"""

from __future__ import annotations

import math
import os as _os
from dataclasses import dataclass, field

# --------------------------------------------------------------------------- #
# Connectivity                                                                #
# --------------------------------------------------------------------------- #
# PX4 SITL exposes the offboard MAVLink on UDP 14540. MAVSDK >= 2.0 wants the
# explicit `udpin://` scheme; older builds accept `udp://:14540`. Override with
# the AEROTHON_MAVLINK_URL env var if your MAVSDK differs.
MAVLINK_URL: str = "udpin://0.0.0.0:14540"
MAVLINK_URL_FALLBACK: str = "udp://:14540"

# Gazebo Transport topics (read straight from gz — NO ROS bridge in the loop).
GZ_CAMERA_TOPIC: str = "/arducam"
GZ_RANGEFINDER_TOPIC: str = "/drone/rangefinder"
GZ_SERVO_TOPIC_SUFFIX: str = "/servo_0"
GZ_SERVO_TOPIC_DEFAULT: str = "/model/aerothon_drone_0/servo_0"

# --------------------------------------------------------------------------- #
# Aircraft spawn — the drone's OWN NED origin (not arena knowledge)           #
# --------------------------------------------------------------------------- #
# MAVSDK's local NED frame is anchored at the spawn point with North aligned to
# world +Y (the aircraft boots facing world +Y / "north"). Must match
# PX4_GZ_MODEL_POSE in run_arena.sh.
SPAWN_X: float = -4.0          # world east  (m)
SPAWN_Y: float = -15.0         # world north (m)
SPAWN_YAW_DEG: float = 90.0    # world heading at boot (world +Y)

# --------------------------------------------------------------------------- #
# Delivery zone — the ONLY arena coordinates the rules hand the team          #
# --------------------------------------------------------------------------- #
DELIVERY_X_MIN: float = -20.0
DELIVERY_X_MAX: float = 20.0
DELIVERY_Y_MIN: float = 0.0
DELIVERY_Y_MAX: float = 30.0
# Hard safety inset: NO commanded waypoint is ever allowed closer than this to a wall
# (drone radius ~0.35 m + setpoint overshoot). Everything in the delivery zone is clamped.
DELIVERY_SAFE_MARGIN: float = 1.0

# --------------------------------------------------------------------------- #
# Altitude profile (metres AGL, positive up) — from the rulebook              #
# --------------------------------------------------------------------------- #
ALT_TAKEOFF: float = 5.0
ALT_QR_SCAN: float = 5.0
ALT_CORRIDOR: float = 2.0          # comfortably under the 3 m ceiling (rigid 2.0m corridor altitude)
ALT_CORRIDOR_CEILING: float = 3.0  # hard limit — never exceed inside the corridor
ALT_SURVEY: float = 10.0
ALT_DELIVERY_HOVER: float = 5.0
ALT_POST_DELIVERY: float = 5.0     # Stay at 5.0m post-delivery (zero wasted climb to 10m, smooth Phase 7 handover)
ALT_PERIMETER: float = 6.0         # scout altitude for the exit-banner search

# --------------------------------------------------------------------------- #
# Speed / yaw envelope (m/s, deg/s) — safe + efficient for a real ~2 kg quad   #
# --------------------------------------------------------------------------- #
SPEED_CRUISE: float = 3.0
SPEED_SURVEY: float = 2.4          # Optimized survey speed (increased from 1.8 m/s for faster coverage)
SPEED_CORRIDOR: float = 1.5        # Smooth and responsive between walls/obstacles (increased from 1.0 m/s)
SPEED_VERTICAL: float = 1.5
SPEED_APPROACH: float = 1.0        # final positioning over a target
SPEED_DELIVERY: float = 3.0       # transit speed to delivery target (fast but stable)
# Yaw is minimised throughout (the mission flies one heading), but when a turn IS
# needed it is ramped at this rate and PX4's own yaw rate is capped, so it eases.
YAW_SLEW_RATE_DEG: float = 10.0    # commanded-yaw ramp rate in slew_yaw (10 deg/s)
YAW_RATE_MAX_DEG: float = 10.0     # PX4 MC_YAWRATE_MAX / MPC_YAWRAUTO_MAX cap (10 deg/s)

# --------------------------------------------------------------------------- #
# Camera / field of view (must match models/aerothon_drone/model.sdf)         #
# --------------------------------------------------------------------------- #
IMG_W: int = 1280
IMG_H: int = 960
HFOV_RAD: float = 1.74             # horizontal_fov in the SDF


def vfov_rad() -> float:
    """Vertical FOV from the horizontal FOV and the 4:3 aspect ratio."""
    return 2.0 * math.atan(math.tan(HFOV_RAD / 2.0) * (IMG_H / IMG_W))


def ground_footprint(altitude: float) -> tuple[float, float]:
    """Nadir ground footprint (width_x, depth_y) in metres at a given altitude."""
    w = 2.0 * altitude * math.tan(HFOV_RAD / 2.0)
    h = 2.0 * altitude * math.tan(vfov_rad() / 2.0)
    return w, h


def metres_per_pixel(altitude: float) -> float:
    """Approximate ground sampling distance (m/px) for the nadir view."""
    return ground_footprint(altitude)[0] / IMG_W

# --------------------------------------------------------------------------- #
# Gimbal pitch (rad): 0 = forward, +pi/2 = straight down                      #
# --------------------------------------------------------------------------- #
GIMBAL_DOWN: float = math.pi / 2.0      # 1.5708 -> nadir
GIMBAL_FORWARD: float = 0.0
GIMBAL_SCOUT: float = 0.785             # 45 deg down (exit banner scout angle)
GIMBAL_SCOUT_STEEP: float = 1.2         # ~69 deg down

# --------------------------------------------------------------------------- #
# Exit banner scout (new phase before corridor exit)                           #
# --------------------------------------------------------------------------- #
EXIT_SCOUT_ALT: float = 5.0             # m — scout altitude (lower than survey for banner vis)
EXIT_SCOUT_DESCEND_ALT: float = 1.5    # m — descend to this before starting exit corridor
EXIT_SCOUT_GIMBAL: float = 0.785       # 45 deg — sees both vertical/horizontal banners
EXIT_SCOUT_BANNER_MIN_FRAC: float = 0.005  # minimum banner area fraction to confirm detection
EXIT_BANNER_MIN_AREA_FRAC: float = 0.0005  # 0.05% of frame — detect banner even a little
EXIT_LAND_SETTLE_S: float = 1.5        # s — hover settle buffer before touchdown landing
EXIT_SCOUT_TIMEOUT_S: float = 40.0     # max time for the scout sweep

# --------------------------------------------------------------------------- #
# Lawn-mower survey                                                           #
# --------------------------------------------------------------------------- #
SURVEY_SIDELAP: float = 0.30        # fractional overlap between adjacent strips
SURVEY_MARGIN: float = 2.0          # keep this far inside the delivery walls
SURVEY_ALONG_X: bool = True         # run strips along the long (40 m / X) axis
# Fly the whole survey at ONE fixed heading (north): pure translation, no yaw spin
# between waypoints (smooth) and a fixed nadir footprint orientation (exact projection).
SURVEY_HEADING_DEG: float = 0.0
# Clearance kept around a red zone *once detected* when rerouting a survey leg.
RED_CLEARANCE_M: float = 2.5


@dataclass(frozen=True)
class SurveyBounds:
    x_min: float = DELIVERY_X_MIN + SURVEY_MARGIN
    x_max: float = DELIVERY_X_MAX - SURVEY_MARGIN
    y_min: float = DELIVERY_Y_MIN + SURVEY_MARGIN
    y_max: float = DELIVERY_Y_MAX - SURVEY_MARGIN


SURVEY_BOUNDS = SurveyBounds()

# --------------------------------------------------------------------------- #
# Perception thresholds                                                        #
# --------------------------------------------------------------------------- #
# OpenCV HSV: H in [0,179], S/V in [0,255].
GREEN_HSV_LOW: tuple[int, int, int] = (40, 80, 40)
GREEN_HSV_HIGH: tuple[int, int, int] = (85, 255, 255)

# Red wraps the hue circle, so two bands.
RED_HSV_LOW_1: tuple[int, int, int] = (0, 100, 80)
RED_HSV_HIGH_1: tuple[int, int, int] = (10, 255, 255)
RED_HSV_LOW_2: tuple[int, int, int] = (170, 100, 80)
RED_HSV_HIGH_2: tuple[int, int, int] = (179, 255, 255)

# A green detection counts as "the banner" above this fraction of the frame.
BANNER_MIN_AREA_FRAC: float = 0.01
# Reactive red avoidance trips when this fraction of the central nadir ROI is red.
RED_NADIR_FRAC_TRIGGER: float = 0.06
# Central ROI (fraction of width/height) used for the reactive red check.
NADIR_ROI_FRAC: float = 0.5

# --------------------------------------------------------------------------- #
# QR-board detection (scan-high / read-low)                                   #
# --------------------------------------------------------------------------- #
# At ALT_SURVEY (10 m) a 1 m QR is only ~1.9 px/module — far below ZBar's ~3-4
# px/module decode floor — so the survey DETECTS the boards (a 1 m board is an
# easy ~54 px square) and the drone descends to ALT_DELIVERY_HOVER (5 m) over each
# to actually decode + match. These tune the altitude-agnostic board detector.
BOARD_SIZE_M: float = 1.0           # physical board edge (models/qr_boards/model.sdf)
BOARD_AREA_MIN_FRAC: float = 0.30   # accept blobs from 0.30x ..
BOARD_AREA_MAX_FRAC: float = 3.0    # .. 3.0x the expected 1 m-board pixel area
BOARD_ASPECT_TOL: float = 0.6       # bbox aspect within [1-tol, 1/(1-tol)] (~0.4..2.5)
BOARD_MIN_EXTENT: float = 0.35      # contour-area / bbox-area: a board fills its box
BOARD_MAX_SAT: float = 60           # mean HSV saturation gate (QR is grey/B+W, not red/green)
BOARD_CANNY_LO: int = 50
BOARD_CANNY_HI: int = 150

# --------------------------------------------------------------------------- #
# QR Code Visual Matcher (RPi5 CPU + IMX708 ArduCam — zero ML models)       #
# --------------------------------------------------------------------------- #
WARP_OUT_SIZE: int = 200            # Fixed warp output size for consistent ORB features
ORB_NFEATURES: int = 800            # ORB keypoint budget (fast on Pi 5 CPU, 25+ FPS)
ORB_MATCH_RATIO: float = 0.70       # Lowe's ratio test threshold (m.distance < ratio * n.distance)
ORB_MIN_GOOD_MATCHES_SURVEY: int = 12   # Min good matches to declare match at 10m survey
ORB_MIN_GOOD_MATCHES_DELIVERY: int = 25 # Min good matches to declare match at 5m delivery hover
PATTERN_CANONICAL_SIZE: int = 200    # Back-compat alias for WARP_OUT_SIZE
PATTERN_MATCH_THRESHOLD_SURVEY: float = 0.50  # Back-compat alias
PATTERN_MATCH_THRESHOLD_DELIVERY: float = 0.80 # Back-compat alias
PATTERN_MIN_STD: float = 15.0                # min pixel std dev to confirm structured pattern
PATTERN_UPSCALE: float = 2.0                 # ROI upscale factor before perspective rectification
BOARD_DILATE_PX: int = 9            # fuse the QR's many module edges into one blob
BOARD_CANDIDATE_MERGE_M: float = 2.0   # world-distance under which two hits are one board
QR_UPSCALE: float = 3.0            # ROI upscale factor for the close-in (5 m) decode
IDENTIFY_READ_TIMEOUT_S: float = 6.0   # max time spent reading a board at 5 m

# Shadow & Flat-Surface Rejection Tuning (rejects obstacle & drone shadows)
BOARD_MIN_INTERIOR_STD: float = 28.0    # Min pixel std dev inside candidate interior (rejects uniform shadows)
BOARD_MIN_INTERIOR_DYN: int = 70        # Min dynamic range (max - min) in candidate interior
BOARD_MIN_WHITE_FRAC: float = 0.10      # Min fraction of bright modules (> 150) in interior
BOARD_MIN_DARK_FRAC: float = 0.10       # Min fraction of dark modules (< 100) in interior
ORB_RANSAC_REPROJ_THRESH: float = 8.0   # RANSAC homography inlier reprojection threshold (px)
SURVEY_MATCH_CONFIRM_FRAMES: int = 2    # Consecutive matching frames required to lock target at 10m

# --------------------------------------------------------------------------- #
# Drone Dimensions & Safe Bubble                                              #
# --------------------------------------------------------------------------- #
DRONE_WHEELBASE_DIAG_M: float = 0.80   # Wheelbase: 0.80m diagonally prop tip to prop tip
DRONE_RADIUS_M: float = 0.40           # Drone physical radius (40cm = 0.40m)
BUBBLE_RADIUS_M: float = 0.50          # Safe bubble radius (50cm = 0.50m -> effective 1.0m diagonal)
SAFETY_BUFFER_M: float = 0.10          # Safety buffer clearance (10cm = 0.10m)

# --------------------------------------------------------------------------- #
# Tolerances & timing                                                         #
# --------------------------------------------------------------------------- #
POS_TOL: float = 0.5               # m — horizontal "arrived" radius
ALT_TOL: float = 0.3               # m
YAW_TOL_DEG: float = 5.0

# Visual-servo centering (QR delivery target, entrance/exit banners). The loop tolerates
# transient missed detections (it does NOT abort on the first miss) and keeps nudging
# toward the projected target until the normalised pixel offset is under CENTER_TOL_NORM.
CENTER_MAX_MISSES: int = 5          # consecutive missed detections before giving up
CENTER_TOL_NORM: float = 0.12       # |offset| buffer (fraction of half-frame) counted as centered (~12% buffer)
CENTER_MAX_ITERS: int = 8           # fast settling (was 12)
SETPOINT_RATE_HZ: float = 10.0     # offboard setpoint stream rate
ARRIVAL_TIMEOUT_S: float = 60.0    # per-waypoint safety timeout
BANNER_SEARCH_TIMEOUT_S: float = 45.0
QR_SCAN_TIMEOUT_S: float = 30.0
DELIVERY_LOWER_TIME_S: float = 8.0  # simulated pulley descent (5 m of cable)

# Initial QR scan: the drone steps through a small box around its OWN current position
# (no known QR coordinate) while decoding, until it reads one.
QR_SEARCH_HALF: float = 3.0         # half-extent (m) of the search box each side
QR_SEARCH_STEP: float = 2.0         # spacing (m) between search points
# Decode runs DURING the takeoff climb; once at altitude the mission waits at most this
# long for the value before proceeding (only then does the expanding search kick in), so
# the drone starts moving ~0.5 s after reaching altitude instead of hovering.
QR_SCAN_SETTLE_S: float = 0.5

# --------------------------------------------------------------------------- #
# Runtime / resource budget
# The gz camera streams faster than perception needs; run the heavy decode (pyzbar/HSV)
# at this rate, not per frame, to keep the CPU cool.
PERCEPTION_HZ: float = 5.0
# During the lawnmower survey, use a lower rate — the lightweight decode_qrs_survey()
# runs in one batch thread so 3 Hz is enough (drone moves ~1 m per frame at survey speed).
SURVEY_PERCEPTION_HZ: float = 5.0
# Gentle horizontal acceleration so survey turns ease in/out (real-drone smooth).
MPC_ACC_HOR: float = 1.5             # m/s² — reduced from 2.0 for smoother acceleration
MPC_JERK_MAX: float = 4.0           # m/s³ — PX4 MPC_JERK_MAX cap (lower = smoother)
MPC_ACC_DOWN_MAX: float = 1.5       # m/s² — vertical deceleration cap
MPC_ACC_UP_MAX: float = 1.5         # m/s² — vertical acceleration cap
MPC_LAND_SPEED: float = 0.3         # m/s — slow final descent for smooth landing

# Live pipeline windows (grayscale QR / HSV green / HSV red). Off via AEROTHON_VIZ=0;
# frames are downscaled to VIZ_MAX_W before imshow.
VIZ_ENABLED: bool = _os.environ.get("AEROTHON_VIZ", "1") != "0"
VIZ_MAX_W: int = 640
VIZ_REFRESH_HZ: float = 15.0       # windows refresh at this rate, independent of perception


@dataclass
class MissionConfig:
    """Bundles the knobs a phase might want to override at runtime."""
    sidelap: float = SURVEY_SIDELAP
    survey_alt: float = ALT_SURVEY
    survey_speed: float = SPEED_SURVEY
    bounds: SurveyBounds = field(default_factory=SurveyBounds)
