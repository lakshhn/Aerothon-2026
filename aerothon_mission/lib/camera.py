"""Camera + sensor I/O over Gazebo Transport (no ROS) and the shared blackboard.

* ``Blackboard`` — thread-safe hand-off between the gz-transport callback threads
  and the asyncio flight loop: latest BGR frame, forward range, a ``pose_fn`` so
  perception can snapshot the aircraft pose at frame time, and mission-discovered
  state (the target QR value, its world position, the latest decoded QR + bbox for
  the live window, and red keep-out regions).
* ``GzIO`` — a single ``gz.transport13.Node`` that subscribes the camera + range
  and publishes the gimbal servo. gz runs the subscription callbacks on its own
  threads, so there is no executor/spin loop to run; we just keep the Node alive.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

import numpy as np

from gz.msgs10.double_pb2 import Double
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node

from .. import config

log = logging.getLogger("aerothon.camera")

# Fully-qualified gz message name required by Publisher.publish_raw.
_GZ_DOUBLE = "gz.msgs.Double"
# gz.msgs.PixelFormatType values we handle (a plain camera defaults to RGB_INT8).
_PF_RGB_INT8 = 3
_PF_BGR_INT8 = 8

# (x, y, w, h) pixel bbox of a QR, in full-resolution camera pixels.
Bbox = tuple[int, int, int, int]


class Blackboard:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._frame: Optional[np.ndarray] = None
        self._frame_stamp: float = 0.0
        self._range_m: float = float("inf")
        self._range_stamp: float = 0.0
        # Callback returning (x, y, altitude, yaw_deg) in world coords.
        self.pose_fn: Optional[Callable[[], tuple[float, float, float, float]]] = None
        # Mission-discovered state.
        self.target_qr_value: Optional[str] = None       # the start QR we must deliver to
        self.target_pattern: Optional[Any] = None        # captured visual pattern signature (PatternSignature)
        self.target_qr_world: Optional[tuple[float, float]] = None
        self.last_seen_qr: Optional[str] = None           # most recently decoded QR/pattern
        self.last_seen_sim: float = 0.0                   # similarity score of latest pattern
        self.last_qr_bbox: Optional[Bbox] = None          # its bbox (full-res px) for viz
        self.last_qr_quad: Optional[np.ndarray] = None    # its corner polygon (full-res px)
        self.red_keepout: list[tuple[float, float, float]] = []   # (x, y, radius)
        self.red_rect: Optional[tuple[float, float, float, float]] = None  # mapped red zone (x0,y0,x1,y1)
        # QR boards detected at survey altitude (too high to decode) — world centroids the
        # delivery phase descends over to read, plus their latest viz bboxes (full-res px).
        self.board_cands: list[tuple[float, float]] = []
        self.board_boxes: list[Bbox] = []
        self.seen_qr_locations: list[tuple[str, float, float]] = []

    # ---- camera ---------------------------------------------------------- #
    def set_frame(self, frame: np.ndarray) -> None:
        with self._lock:
            self._frame = frame
            self._frame_stamp = time.monotonic()

    def get_frame(self) -> tuple[Optional[np.ndarray], float]:
        with self._lock:
            return (None if self._frame is None else self._frame.copy()), self._frame_stamp

    def peek_frame(self) -> Optional[np.ndarray]:
        """Latest frame WITHOUT copying — read-only use only (the viz thread).

        ``set_frame`` always rebinds to a fresh array, so the returned reference stays
        valid even if a new frame lands mid-read; we never mutate it in place.
        """
        return self._frame

    def wait_for_frame(self, timeout: float = 10.0) -> Optional[np.ndarray]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame, _ = self.get_frame()
            if frame is not None:
                return frame
            time.sleep(0.05)
        return None

    # ---- rangefinder ----------------------------------------------------- #
    def set_range(self, r: float) -> None:
        with self._lock:
            self._range_m = r
            self._range_stamp = time.monotonic()

    def get_range(self) -> float:
        with self._lock:
            return self._range_m

    # ---- pose ------------------------------------------------------------ #
    def get_pose(self) -> Optional[tuple[float, float, float, float]]:
        return self.pose_fn() if self.pose_fn else None

    # ---- red keep-out map ------------------------------------------------ #
    def add_keepout(self, x: float, y: float, radius: float) -> None:
        with self._lock:
            for i, (kx, ky, kr) in enumerate(self.red_keepout):
                if (kx - x) ** 2 + (ky - y) ** 2 < (kr + radius) ** 2:
                    self.red_keepout[i] = ((kx + x) / 2, (ky + y) / 2, max(kr, radius))
                    return
            self.red_keepout.append((x, y, radius))

    def keepout_regions(self) -> list[tuple[float, float, float]]:
        with self._lock:
            return list(self.red_keepout)

    # ---- detected QR boards (scan-high / read-low) ----------------------- #
    def add_board_candidate(self, x: float, y: float,
                            merge_dist: float = config.BOARD_CANDIDATE_MERGE_M) -> None:
        """Record a detected board's world centroid, merging hits within ``merge_dist``
        (running average) so one board seen across several frames stays one candidate."""
        with self._lock:
            for i, (cx, cy) in enumerate(self.board_cands):
                if (cx - x) ** 2 + (cy - y) ** 2 < merge_dist ** 2:
                    self.board_cands[i] = ((cx + x) / 2.0, (cy + y) / 2.0)
                    return
            self.board_cands.append((x, y))

    def board_candidates(self) -> list[tuple[float, float]]:
        with self._lock:
            return list(self.board_cands)

    def set_board_boxes(self, boxes: list[Bbox]) -> None:
        with self._lock:
            self.board_boxes = list(boxes)

    def get_board_boxes(self) -> list[Bbox]:
        with self._lock:
            return list(self.board_boxes)

    def set_red_rect(self, rect: Optional[tuple[float, float, float, float]]) -> None:
        """Persist the mapped red-zone rectangle so later phases (the exit scout) avoid it."""
        with self._lock:
            self.red_rect = rect

    def get_red_rect(self) -> Optional[tuple[float, float, float, float]]:
        with self._lock:
            return self.red_rect

    def set_target_pattern(self, pattern: Any, label: str = "PATTERN_TARGET") -> None:
        with self._lock:
            self.target_pattern = pattern
            self.target_qr_value = getattr(pattern, "label", label)

    def get_target_pattern(self) -> Optional[Any]:
        with self._lock:
            return self.target_pattern

    # ---- currently-decoded QR (for the live gray window) ----------------- #
    def set_last_seen(self, value: Optional[str], bbox: Optional[Bbox] = None,
                      quad: Optional[np.ndarray] = None) -> None:
        with self._lock:
            self.last_seen_qr = value
            self.last_qr_bbox = bbox
            self.last_qr_quad = quad

    def set_last_pattern_match(self, similarity: float, bbox: Optional[Bbox] = None,
                               quad: Optional[np.ndarray] = None, label: str = "PATTERN") -> None:
        with self._lock:
            self.last_seen_qr = f"{label} (conf={similarity:.0%})" if isinstance(similarity, float) else f"{label}"
            self.last_qr_bbox = bbox
            self.last_qr_quad = quad

    def get_last_seen(self) -> Optional[str]:
        with self._lock:
            return self.last_seen_qr

    def get_last_bbox(self) -> Optional[Bbox]:
        with self._lock:
            return self.last_qr_bbox

    def get_last_quad(self) -> Optional[np.ndarray]:
        with self._lock:
            return self.last_qr_quad

    def add_seen_qr(self, data: str, x: float, y: float, merge_dist: float = 2.0) -> bool:
        """Register a decoded QR code, deduplicating based on physical distance."""
        with self._lock:
            for (seen_data, cx, cy) in self.seen_qr_locations:
                if seen_data == data and (cx - x) ** 2 + (cy - y) ** 2 < merge_dist ** 2:
                    return False
            self.seen_qr_locations.append((data, x, y))
            return True


class GzIO:
    """Owns the gz Node and exposes a small sync API."""

    def __init__(self, blackboard: Blackboard | None = None) -> None:
        self.bb = blackboard or Blackboard()
        self._node: Node | None = None
        self._gimbal_pub = None
        self._servo_topic: str = config.GZ_SERVO_TOPIC_DEFAULT

    # ------------------------------------------------------------------ #
    def start(self) -> None:
        self._node = Node()
        self._node.subscribe(Image, config.GZ_CAMERA_TOPIC, self._on_image)
        self._node.subscribe(LaserScan, config.GZ_RANGEFINDER_TOPIC, self._on_scan)
        self._servo_topic = self._discover_servo_topic()
        self._gimbal_pub = self._node.advertise(self._servo_topic, Double)
        log.info("gz I/O up: cam=%s range=%s servo=%s",
                 config.GZ_CAMERA_TOPIC, config.GZ_RANGEFINDER_TOPIC, self._servo_topic)

    def _discover_servo_topic(self) -> str:
        """Find the model-scoped servo topic (e.g. /model/aerothon_drone_0/servo_0)."""
        try:
            topics = list(self._node.topic_list()) if self._node else []
        except Exception as exc:  # noqa: BLE001
            log.warning("topic_list failed (%s); using default servo topic", exc)
            topics = []
        for t in topics:
            if t.endswith(config.GZ_SERVO_TOPIC_SUFFIX):
                return t
        return config.GZ_SERVO_TOPIC_DEFAULT

    # ------------------------------------------------------------------ #
    # Subscriptions (run on gz-transport threads)                        #
    # ------------------------------------------------------------------ #
    def _on_image(self, msg: Image) -> None:
        try:
            h, w = msg.height, msg.width
            if h == 0 or w == 0:
                return
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            stride = msg.step if msg.step else w * 3
            if buf.size < h * stride:
                return
            px = buf[:h * stride].reshape(h, stride)[:, :w * 3].reshape(h, w, 3)
            # OpenCV downstream wants BGR. A plain gz camera emits RGB_INT8; swap to
            # BGR. If it is already BGR_INT8, keep it. Copy -> contiguous either way.
            if msg.pixel_format_type == _PF_BGR_INT8:
                self.bb.set_frame(px.copy())
            else:
                self.bb.set_frame(px[:, :, ::-1].copy())
        except Exception as exc:  # noqa: BLE001
            log.warning("image decode failed: %s", exc)

    def _on_scan(self, msg: LaserScan) -> None:
        for r in msg.ranges:
            if msg.range_min <= r <= msg.range_max:
                self.bb.set_range(float(r))
                return
        self.bb.set_range(float("inf"))

    # ------------------------------------------------------------------ #
    # Gimbal output                                                      #
    # ------------------------------------------------------------------ #
    def set_gimbal(self, angle_rad: float) -> None:
        if self._gimbal_pub is None:
            return
        msg = Double()
        msg.data = float(angle_rad)
        self._gimbal_pub.publish_raw(msg.SerializeToString(), _GZ_DOUBLE)

    def shutdown(self) -> None:
        # gz has no explicit unsubscribe-all; dropping the refs tears it down on GC.
        self._gimbal_pub = None
        self._node = None
        log.info("gz I/O shut down")
