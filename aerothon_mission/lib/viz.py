"""Live pipeline windows — continuous, mode-driven, decoupled from perception.

One dedicated thread owns every ``cv2.imshow``/``waitKey`` (highgui is not thread-safe
across threads). It **pulls** the latest camera frame every tick, downscales it once,
and renders the overlays itself — so the feed is always live and smooth
(≈``VIZ_REFRESH_HZ``) regardless of how often/slowly perception decodes. The mission
only sets a cheap *mode*:

  * ``gray``  — grayscale+CLAHE QR window: a TARGET/SEEN/MATCH banner + the latest QR
                bounding box (both read from the blackboard; no decoding here)
  * ``hsv``   — one persistent "HSV" window whose content is the **green** banner mask
                or the **red** zone mask (switches by phase; stays up the whole time)

So during the survey both windows are up (gray + red); after delivery only HSV (green)
remains, etc. Disable with env ``AEROTHON_VIZ=0``.
"""

from __future__ import annotations

import logging
import threading

import cv2

from .. import config
from . import perception
from .camera import Blackboard

log = logging.getLogger("aerothon.viz")

WIN_QR = "QR (gray+CLAHE)"
WIN_HSV = "HSV"


def _fit(img, max_w: int):
    h, w = img.shape[:2]
    if w <= max_w:
        return img
    return cv2.resize(img, (max_w, int(h * max_w / float(w))), interpolation=cv2.INTER_AREA)


class Viz:
    def __init__(self, blackboard: Blackboard) -> None:
        self.bb = blackboard
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._shown: set[str] = set()
        # (gray_on, hsv) where hsv in {"green", "red", None}. Tuple assignment is
        # atomic in CPython, so no lock is needed for this single field.
        self._mode: tuple[bool, str | None] = (False, "green")

    def set_mode(self, gray: bool, hsv: str | None) -> None:
        self._mode = (gray, hsv)

    def start(self) -> None:
        if not config.VIZ_ENABLED:
            log.info("viz disabled (AEROTHON_VIZ=0)")
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        log.info("viz windows enabled")

    def _loop(self) -> None:
        wait_ms = max(1, int(1000.0 / config.VIZ_REFRESH_HZ))
        warned = False
        while not self._stop.is_set():
            try:
                frame = self.bb.peek_frame()
                if frame is not None:
                    small = _fit(frame, config.VIZ_MAX_W)
                    gray_on, hsv = self._mode
                    # The green box is the real polygon from the last pyzbar decode
                    # (full-res px); gray_overlay scales it to this view. Accurate and
                    # stable — no per-frame cv2 detection that could be wrong or throw.
                    quad = self.bb.get_last_quad() if gray_on else None
                    # Boards detected at survey altitude (too small to decode up high) are
                    # drawn thin yellow, so the window visibly shows ALL boards being found.
                    boards = self.bb.get_board_boxes() if gray_on else None
                    self._show_or_hide(WIN_QR, gray_on, lambda: perception.gray_overlay(
                        small, self.bb.target_qr_value, self.bb.get_last_seen(),
                        self.bb.get_last_bbox(), src_w=config.IMG_W, quad=quad, boards=boards))
                    self._show_or_hide(WIN_HSV, hsv is not None,
                                       lambda: self._hsv_view(small, hsv))
                cv2.waitKey(wait_ms)
            except cv2.error as exc:  # one bad frame / transient highgui error
                if not warned:
                    log.warning("viz render hiccup (%s); if persistent install full "
                                "opencv-python or set AEROTHON_VIZ=0", exc)
                    warned = True
                cv2.waitKey(wait_ms)

    @staticmethod
    def _hsv_view(small, hsv: str | None):
        if hsv == "red":
            img = perception.red_overlay(small)
            label, colour = "RED ZONE", (0, 0, 255)
        else:
            img = perception.green_view(small, None)
            label, colour = "GREEN BANNER", (0, 255, 0)
        cv2.putText(img, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        return img

    def _show_or_hide(self, name: str, on: bool, make) -> None:
        if on:
            cv2.imshow(name, make())
            self._shown.add(name)
        elif name in self._shown:
            cv2.destroyWindow(name)
            self._shown.discard(name)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
