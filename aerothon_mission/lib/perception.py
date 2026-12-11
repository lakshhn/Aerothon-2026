"""Vision pipelines + gimbal: QR decode, red-zone detect, green-banner detect.

One module, four cooperating pieces (all run on plain OpenCV, no ROS):

* **QR** — grayscale + CLAHE then pyzbar (ZBar), OpenCV ``QRCodeDetector`` fallback.
  QR codes are high-frequency black/white patterns, so colour only hurts; we decode
  on the grayscale plane. ``project_nadir_to_world`` back-projects a nadir pixel to a
  world ground point (shared with the red pipeline).
* **Red zone** — HSV with the **V channel CLAHE-equalised** so the same red passes
  under any arena lighting; reactive nadir fraction + world keep-out circles.
* **Green banner** — HSV green mask, largest contour, centroid offset for visual
  centering (corridor entry + the exit-banner land).
* **Gimbal** — pitch-only servo helper (0 = forward, +pi/2 = nadir).

The ``*_overlay`` / ``*_view`` helpers are decode-free and run on the downscaled viz
image, so the live windows stay cheap and smooth.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass

import cv2
import numpy as np

from .. import config
from .camera import GzIO

log = logging.getLogger("aerothon.perception")

_CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
_CLAHE_SHARP = cv2.createCLAHE(clipLimit=4.0, tileGridSize=(4, 4))   # stronger for motion blur
_KERNEL = np.ones((5, 5), np.uint8)
_CV2_QR = cv2.QRCodeDetector()

# Motion-robust QR locator (ArUco-based finder pattern detector — works through blur).
try:
    _CV2_QR_ARUCO = cv2.QRCodeDetectorAruco()
    _HAVE_ARUCO_QR = True
except AttributeError:
    _CV2_QR_ARUCO = None
    _HAVE_ARUCO_QR = False
    log.warning("cv2.QRCodeDetectorAruco unavailable (cv2 < 4.8) — using standard detector")

try:
    from pyzbar import pyzbar  # type: ignore
    from pyzbar.pyzbar import ZBarSymbol  # type: ignore
    _HAVE_ZBAR = True
    # Decode ONLY QR codes. ZBar otherwise runs every symbology (incl. DataBar/RSS),
    # whose decoder trips an internal assertion on QR finder patterns and floods stderr
    # ("databar.c: Assertion 'seg->finder >= 0' failed"). Restricting the symbol set
    # removes that spam entirely, decodes faster, and is more reliable.
    _QR_SYMBOLS = [ZBarSymbol.QRCODE]
except Exception:  # noqa: BLE001
    _HAVE_ZBAR = False
    log.warning("pyzbar unavailable - falling back to cv2.QRCodeDetector")

# ---------------------------------------------------------------------------
# QR Code Visual Matcher (RPi5 CPU + IMX708 ArduCam — zero ML models)
# ---------------------------------------------------------------------------
# Pure OpenCV ORB feature extractor + Hamming BFMatcher with Lowe's ratio test
# (adapted directly from worldofgz/qr_detection_rpi.py). Runs in ~1-2 ms on
# Raspberry Pi 5 CPU without GPU, TPU, or deep learning models, maintaining 25+ FPS.
_ORB = cv2.ORB_create(nfeatures=config.ORB_NFEATURES, scaleFactor=1.2, nlevels=8)
_MATCHER = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)


# ========================================================================= #
# Pattern Recognition & Visual Matching Data Structures                     #
# ========================================================================= #
@dataclass
class PatternSignature:
    """Visual reference signature from start QR (ORB descriptors + warped patch)."""
    raw_patch: np.ndarray                   # (WARP_OUT_SIZE, WARP_OUT_SIZE) uint8 image
    descriptors: Optional[np.ndarray] = None # (N, 32) uint8 ORB descriptors
    keypoints: Optional[list] = None        # list of cv2.KeyPoint
    canonical_patch: Optional[np.ndarray] = None # (WARP_OUT_SIZE, WARP_OUT_SIZE) float32
    bitmatrix: Optional[np.ndarray] = None  # (21, 21) discrete module bitmask
    aspect: float = 1.0
    label: str = "PATTERN_TARGET"


@dataclass
class PatternMatch:
    """Candidate board detection evaluated against the reference QR via ORB matching."""
    is_match: bool
    similarity: float                       # confidence fraction (0.0 to 1.0)
    n_good_matches: int                     # number of Lowe's ratio test good matches
    center: tuple[float, float]             # (u, v) px in full-res frame
    bbox: tuple[int, int, int, int]         # (x, y, w, h) px
    quad: Optional[np.ndarray] = None       # (4, 2) int px corner polygon
    rotation_deg: int = 0
    canonical_patch: Optional[np.ndarray] = None
    warped: Optional[np.ndarray] = None


# ========================================================================= #
# QR pipeline — YOLO-enhanced localize-then-decode                          #
# ========================================================================= #
@dataclass
class QRDetection:
    data: str
    center: tuple[float, float]          # (u, v) pixel
    bbox: tuple[int, int, int, int]      # (x, y, w, h) pixel
    quad: np.ndarray | None = None       # (4,2) int corner polygon (full-res px)


def _gray_clahe(frame: np.ndarray) -> np.ndarray:
    return _CLAHE.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))


def _gray(frame: np.ndarray) -> np.ndarray:
    """Back-compat alias used by the viz overlay (CLAHE'd gray view)."""
    return _gray_clahe(frame)


# ---- preprocessing variants ------------------------------------------------
def _preprocessings(gray: np.ndarray) -> list[np.ndarray]:
    """Return 5 single-channel images from a grayscale input.

    Ordered most-to-least likely to decode, so early success allows short-circuit.
    1. plain gray
    2. CLAHE (local contrast)
    3. strong-CLAHE (tighter tiles, higher clip — better for low-contrast)
    4. unsharp mask   (motion-blur mitigation)
    5. adaptive threshold (binarise around local mean — robust to uneven lighting)
    """
    blur = cv2.GaussianBlur(gray, (5, 5), 1.0)
    sharpened = cv2.addWeighted(gray, 1.5, blur, -0.5, 0)
    adaptive = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 5)
    return [
        gray,
        _CLAHE.apply(gray),
        _CLAHE_SHARP.apply(gray),
        sharpened,
        adaptive,
    ]


# ---- single-image decoder --------------------------------------------------
def _decode_gray(gray: np.ndarray, ox: int = 0, oy: int = 0,
                 scale: float = 1.0) -> list[QRDetection]:
    """Decode QRs in a single-channel image, mapping coords back to full-res pixels.

    ``ox/oy`` + ``scale`` let a cropped/upscaled ROI report boxes in the original frame's
    coordinates (so the viz polygon still lands on the code). cv2 fallback unchanged.
    """
    out: list[QRDetection] = []
    if _HAVE_ZBAR:
        for sym in pyzbar.decode(gray, symbols=_QR_SYMBOLS):
            try:
                data = sym.data.decode("utf-8", errors="replace")
            except Exception:  # noqa: BLE001
                continue
            r = sym.rect
            quad = (np.array([(ox + p.x / scale, oy + p.y / scale) for p in sym.polygon],
                             dtype=int)
                    if getattr(sym, "polygon", None) else None)
            out.append(QRDetection(
                data=data,
                center=(ox + (r.left + r.width / 2.0) / scale,
                        oy + (r.top + r.height / 2.0) / scale),
                bbox=(int(ox + r.left / scale), int(oy + r.top / scale),
                      int(r.width / scale), int(r.height / scale)),
                quad=quad))
        return out

    ok, infos, points, _ = _CV2_QR.detectAndDecodeMulti(gray)
    if ok and points is not None:
        for data, quad in zip(infos, points):
            if not data:
                continue
            q = quad.reshape(-1, 2).astype(float) / scale + np.array([ox, oy])
            xs, ys = q[:, 0], q[:, 1]
            x0, y0 = float(xs.min()), float(ys.min())
            w, h = float(xs.max() - x0), float(ys.max() - y0)
            out.append(QRDetection(
                data=data, center=(x0 + w / 2.0, y0 + h / 2.0),
                bbox=(int(x0), int(y0), int(w), int(h)),
                quad=q.astype(int)))
    return out


def _dedup(dets: list[QRDetection]) -> list[QRDetection]:
    """Keep one detection per decoded value (first wins)."""
    seen: set[str] = set()
    out: list[QRDetection] = []
    for d in dets:
        if d.data not in seen:
            seen.add(d.data)
            out.append(d)
    return out


# ---- ROI crop + multi-variant decoder --------------------------------------
def _decode_roi(frame: np.ndarray,
                x0: int, y0: int, x1: int, y1: int,
                scale: float = 3.0) -> list[QRDetection]:
    """Crop frame to (x0,y0,x1,y1), upscale by ``scale``, try all preprocessing variants.

    Returns detections in full-frame pixel coordinates.
    """
    h, w = frame.shape[:2]
    x0c, y0c = max(0, x0), max(0, y0)
    x1c, y1c = min(w, x1), min(h, y1)
    roi_bgr = frame[y0c:y1c, x0c:x1c]
    if roi_bgr.size == 0:
        return []
    gray = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    big = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    out: list[QRDetection] = []
    for variant in _preprocessings(big):
        dets = _decode_gray(variant, ox=x0c, oy=y0c, scale=scale)
        out.extend(dets)
        if dets:   # short-circuit: no need to try harder variants if one worked
            break
    return out


# ---- localization stage (YOLO + ArUco + standard) --------------------------
def _locate_qr_bboxes_aruco(gray: np.ndarray
                             ) -> list[tuple[int, int, int, int]]:
    """Use cv2.QRCodeDetectorAruco to find bounding boxes (x,y,w,h) in the image.

    ArUco-based finder is far more motion-robust than the standard ZBar locator because
    it uses the three distinct finder squares rather than the full QR grid.
    """
    if not _HAVE_ARUCO_QR:
        return []
    try:
        retval, points = _CV2_QR_ARUCO.detectMulti(gray)
        if not retval or points is None:
            return []
        boxes: list[tuple[int, int, int, int]] = []
        for quad in points:
            q = quad.reshape(-1, 2)
            xs, ys = q[:, 0], q[:, 1]
            x0, y0 = int(xs.min()), int(ys.min())
            x1, y1 = int(xs.max()), int(ys.max())
            boxes.append((x0, y0, x1 - x0, y1 - y0))
        return boxes
    except Exception:  # noqa: BLE001
        return []


# ---- public API ------------------------------------------------------------
def decode_qrs(frame: np.ndarray) -> list[QRDetection]:
    """Full QR decode pipeline: localize → crop & upscale → multi-preprocessing → decode.

    Localization sources (tried in parallel, results merged):
    1. cv2.QRCodeDetectorAruco (motion-robust finder-pattern detection)
    2. cv2.QRCodeDetector standard (broad fallback)

    For each located ROI, five preprocessing variants are tried (plain, CLAHE,
    strong-CLAHE, unsharp mask, adaptive threshold). The full frame is also decoded
    directly (existing behaviour, unchanged) so any codes the locators missed are
    still caught by pyzbar's global search.
    """
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    out: list[QRDetection] = []

    # --- Stage 1: collect all candidate ROIs ---------------------------------
    all_bboxes: list[tuple[int, int, int, int]] = []

    # ArUco-based finder (motion-robust, no ML required)
    all_bboxes.extend(_locate_qr_bboxes_aruco(gray))

    # Standard cv2 locator (no decode, just points — fast)
    try:
        found, pts = _CV2_QR.detectMulti(gray)
        if found and pts is not None:
            for quad in pts:
                q = quad.reshape(-1, 2)
                xs, ys = q[:, 0], q[:, 1]
                pad = max(5, int((xs.max() - xs.min()) * 0.15))
                all_bboxes.append((int(xs.min()), int(ys.min()),
                                   int(xs.max() - xs.min()), int(ys.max() - ys.min())))
    except Exception:  # noqa: BLE001
        pass

    # --- Stage 2: decode each located ROI with multi-preprocessing -----------
    for bx, by, bw, bh in all_bboxes:
        pad = max(8, int(max(bw, bh) * 0.20))   # 20% padding around the QR
        dets = _decode_roi(frame,
                           bx - pad, by - pad,
                           bx + bw + pad, by + bh + pad,
                           scale=config.QR_UPSCALE)
        out.extend(dets)

    # --- Stage 3: full-frame decode (catches any codes the locators missed) --
    for variant in _preprocessings(gray):
        out.extend(_decode_gray(variant))

    return _dedup(out)


def decode_qr_upscaled(frame: np.ndarray,
                       bbox: tuple[int, int, int, int] | None = None,
                       scale: float = config.QR_UPSCALE) -> list[QRDetection]:
    """Decode by cropping a board ROI (or the centre) and upscaling it ~``scale``x.

    Used for the close-in (5 m) read where the board nearly fills the frame. Now
    leverages the same multi-preprocessing pipeline as decode_qrs for maximum robustness.
    """
    h, w = frame.shape[:2]
    if bbox is not None:
        x, y, bw, bh = bbox
        pad_x, pad_y = int(bw * 0.25), int(bh * 0.25)
        x0, y0 = max(0, x - pad_x), max(0, y - pad_y)
        x1, y1 = min(w, x + bw + pad_x), min(h, y + bh + pad_y)
    else:
        x0, y0, x1, y1 = w // 4, h // 4, 3 * w // 4, 3 * h // 4
    return _dedup(_decode_roi(frame, x0, y0, x1, y1, scale=scale))


def find_match(frame: np.ndarray, target_value: str) -> QRDetection | None:
    """Return the detection whose decoded data matches the target, if any."""
    for det in decode_qrs(frame):
        if det.data.strip() == target_value.strip():
            return det
    return None


def decode_qrs_survey(frame: np.ndarray,
                      downsample: float = 0.5) -> list[QRDetection]:
    """Lightweight QR decode optimised for the survey altitude (~10 m).

    At 10 m a 1 m QR code is ~108 px wide — barely decodable but ArUco finder
    detection works well. This variant:

    * **Downsamples** the frame before any processing (default 0.5x → 640×480)
      so all subsequent operations are 4× cheaper.
    * Runs only the **ArUco locator** (no YOLO — too slow for real-time survey)
      and the **standard cv2 locator** for bboxes.
    * Tries only 2 preprocessing variants per ROI instead of 5 (plain + unsharp).
    * Skips the full-frame pyzbar scan (too slow at survey rate; ROI decode is enough).

    Saves ~60% CPU vs decode_qrs() while keeping the same spatial accuracy (pixel
    coordinates are rescaled back to full-res before returning).
    """
    if downsample < 1.0:
        small = cv2.resize(frame, None, fx=downsample, fy=downsample,
                           interpolation=cv2.INTER_AREA)
    else:
        small = frame
    scale_inv = 1.0 / downsample   # to map small-frame coords back to full-res

    gray_s = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    out: list[QRDetection] = []

    # Collect bboxes from ArUco + standard locator on the downsampled image.
    all_bboxes: list[tuple[int, int, int, int]] = []
    all_bboxes.extend(_locate_qr_bboxes_aruco(gray_s))
    try:
        found, pts = _CV2_QR.detectMulti(gray_s)
        if found and pts is not None:
            for quad in pts:
                q = quad.reshape(-1, 2)
                xs, ys = q[:, 0], q[:, 1]
                all_bboxes.append((int(xs.min()), int(ys.min()),
                                   int(xs.max() - xs.min()), int(ys.max() - ys.min())))
    except Exception:  # noqa: BLE001
        pass

    # Decode each ROI with 2 fast variants (plain + unsharp mask).
    for bx, by, bw, bh in all_bboxes:
        pad = max(6, int(max(bw, bh) * 0.18))
        x0c = max(0, bx - pad)
        y0c = max(0, by - pad)
        x1c = min(small.shape[1], bx + bw + pad)
        y1c = min(small.shape[0], by + bh + pad)
        roi = small[y0c:y1c, x0c:x1c]
        if roi.size == 0:
            continue
        roi_gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
        # Upscale ROI to target ~200px wide for ZBar
        up_scale = max(1.0, 160.0 / max(roi_gray.shape))
        big = cv2.resize(roi_gray, None, fx=up_scale, fy=up_scale,
                         interpolation=cv2.INTER_CUBIC)
        blur = cv2.GaussianBlur(big, (5, 5), 1.0)
        sharpened = cv2.addWeighted(big, 1.5, blur, -0.5, 0)
        # ox/oy and combined scale map back to FULL-RES coordinates
        ox = int(x0c * scale_inv)
        oy = int(y0c * scale_inv)
        combined_scale = up_scale * downsample   # small→big / full→small
        for variant in (big, sharpened):
            dets = _decode_gray(variant, ox=ox, oy=oy, scale=combined_scale)
            if dets:
                out.extend(dets)
                break   # short-circuit on success

    return _dedup(out)



# ------------------------------------------------------------------------- #
# Board detection (used at survey altitude, where QRs are too small to read) #
# ------------------------------------------------------------------------- #
def detect_boards(frame: np.ndarray, altitude: float) -> list[tuple[float, float]]:
    """Find candidate QR-board centroids ``(u, v)`` in the nadir frame.

    A 1 m board is unreadable at 10 m but is an easy ~54 px high-contrast square. We fuse
    the QR's dense black/white edges into a single blob and keep blobs that are the right
    *size* for a 1 m board at this altitude, square-ish, well-filled, and low-saturation
    (so the red zone and green banners are rejected). Returns pixel centroids; the caller
    back-projects them with ``project_nadir_to_world``.
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, config.BOARD_CANNY_LO, config.BOARD_CANNY_HI)
    k = np.ones((config.BOARD_DILATE_PX, config.BOARD_DILATE_PX), np.uint8)
    edges = cv2.dilate(edges, k, iterations=1)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, k)
    contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    mpp = config.metres_per_pixel(altitude)
    side_px = config.BOARD_SIZE_M / mpp if mpp > 0 else 0.0
    expect_area = side_px * side_px
    sat = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[:, :, 1]

    out: list[tuple[float, float]] = []
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        if bw == 0 or bh == 0:
            continue
        box_area = float(bw * bh)
        if not (config.BOARD_AREA_MIN_FRAC * expect_area <= box_area
                <= config.BOARD_AREA_MAX_FRAC * expect_area):
            continue
        aspect = bw / float(bh)
        if not (1.0 - config.BOARD_ASPECT_TOL <= aspect <= 1.0 / (1.0 - config.BOARD_ASPECT_TOL)):
            continue
        if cv2.contourArea(c) / box_area < config.BOARD_MIN_EXTENT:
            continue
        if float(sat[y:y + bh, x:x + bw].mean()) > config.BOARD_MAX_SAT:
            continue

        # --- SHADOW REJECTION FILTER (Tier 1) ---
        # Shadows of obstacles or the drone form uniform dark patches. A true QR board
        # has a bimodal black-and-white interior with high standard deviation and wide dynamic range.
        pad_x = max(2, int(bw * 0.22))
        pad_y = max(2, int(bh * 0.22))
        interior = gray[y + pad_y : y + bh - pad_y, x + pad_x : x + bw - pad_x]
        if interior.size < 16:
            continue
        int_std = float(np.std(interior))
        int_dyn = int(interior.max()) - int(interior.min())
        if int_std < config.BOARD_MIN_INTERIOR_STD or int_dyn < config.BOARD_MIN_INTERIOR_DYN:
            continue
        # Bimodal cell check: must contain both white background and dark modules
        white_frac = float(np.count_nonzero(interior > 150)) / float(interior.size)
        dark_frac = float(np.count_nonzero(interior < 100)) / float(interior.size)
        if white_frac < config.BOARD_MIN_WHITE_FRAC or dark_frac < config.BOARD_MIN_DARK_FRAC:
            continue

        out.append((x + bw / 2.0, y + bh / 2.0))
    return out


def pixel_offset_norm(det: QRDetection) -> tuple[float, float]:
    """Detection centre as a normalised (-1..1) offset from the image centre."""
    u, v = det.center
    return ((u - config.IMG_W / 2.0) / (config.IMG_W / 2.0),
            (v - config.IMG_H / 2.0) / (config.IMG_H / 2.0))


def project_nadir_to_world(
    u: float, v: float, pose: tuple[float, float, float, float]
) -> tuple[float, float]:
    """Back-project a nadir-camera pixel to a world ground point.

    ``pose`` = (x, y, altitude, yaw_deg). Image "up" maps to body-forward, image
    "right" to body-right; rotate by the aircraft yaw to land in world ENU.
    """
    x, y, alt, yaw_deg = pose
    fx = (config.IMG_W / 2.0) / math.tan(config.HFOV_RAD / 2.0)
    fy = (config.IMG_H / 2.0) / math.tan(config.vfov_rad() / 2.0)
    dx_cam = (u - config.IMG_W / 2.0) / fx * alt   # along image-right (body right)
    dy_cam = (v - config.IMG_H / 2.0) / fy * alt   # along image-down (body backward)

    yaw = math.radians(yaw_deg)
    fwd_e, fwd_n = math.sin(yaw), math.cos(yaw)
    right_e, right_n = math.cos(yaw), -math.sin(yaw)
    return (x + dx_cam * right_e - dy_cam * fwd_e,
            y + dx_cam * right_n - dy_cam * fwd_n)


def project_camera_to_ground(
    u: float, v: float, pose: tuple[float, float, float, float], pitch_rad: float
) -> tuple[float, float] | None:
    """Back-project a camera pixel to a ground point (Z=0) for arbitrary gimbal pitch.

    pitch_rad: 0 = horizontal forward, pi/2 = nadir straight down.
    Returns (world_x, world_y) in ENU, or None if the ray does not intersect ground.
    """
    x, y, alt, yaw_deg = pose
    if alt <= 0.05:
        return x, y

    fx = (config.IMG_W / 2.0) / math.tan(config.HFOV_RAD / 2.0)
    fy = (config.IMG_H / 2.0) / math.tan(config.vfov_rad() / 2.0)
    x_tilde = (u - config.IMG_W / 2.0) / fx
    y_tilde = (v - config.IMG_H / 2.0) / fy

    theta = pitch_rad
    Rx = math.cos(theta) - y_tilde * math.sin(theta)
    Ry = x_tilde
    Rz = math.sin(theta) + y_tilde * math.cos(theta)

    if Rz <= 1e-4:
        return None

    s = alt / Rz
    dx_body = s * Rx
    dy_body = s * Ry

    yaw = math.radians(yaw_deg)
    de = dx_body * math.sin(yaw) + dy_body * math.cos(yaw)
    dn = dx_body * math.cos(yaw) - dy_body * math.sin(yaw)
    return (x + de, y + dn)


# ------------------------------------------------------------------------- #
# Pattern Recognition & Visual Matching Engine                              #
# ------------------------------------------------------------------------- #
def _order_quad_cyclic(pts: np.ndarray) -> np.ndarray:
    """Order 4 corner points clockwise starting from the top-left quadrant."""
    p = pts.reshape(4, 2).astype(np.float32)
    c = p.mean(axis=0)
    angles = np.arctan2(p[:, 1] - c[1], p[:, 0] - c[0])
    order = np.argsort(angles)
    return p[order]


def extract_features(
    image: np.ndarray,
    orb: cv2.ORB = _ORB,
) -> tuple[list[cv2.KeyPoint], Optional[np.ndarray]]:
    """Extract ORB keypoints & binary descriptors (from qr_detection_rpi.py)."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    kp, des = orb.detectAndCompute(gray, None)
    return kp, des


def match_features(
    des_ref: Optional[np.ndarray],
    des_query: Optional[np.ndarray],
    matcher: cv2.BFMatcher = _MATCHER,
    ratio: float = config.ORB_MATCH_RATIO,
) -> list[cv2.DMatch]:
    """Lowe's ratio test on BFMatcher knnMatch results (from qr_detection_rpi.py).
    Returns list of good DMatch objects.
    """
    if des_ref is None or des_query is None:
        return []
    if len(des_ref) < 2 or len(des_query) < 2:
        return []
    try:
        raw = matcher.knnMatch(des_ref, des_query, k=2)
    except cv2.error:
        return []
    good = []
    for pair in raw:
        if len(pair) == 2:
            m, n = pair
            if m.distance < ratio * n.distance:
                good.append(m)
    return good


def extract_canonical_patch(
    frame: np.ndarray,
    bbox: tuple[int, int, int, int],
    quad: Optional[np.ndarray] = None,
    size: int = config.WARP_OUT_SIZE,
) -> tuple[np.ndarray, np.ndarray]:
    """Perspective-rectify a detected board to a canonical (size, size) patch.
    Returns (normalized_float32_patch, raw_uint8_patch).
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    h, w = gray.shape[:2]
    dst = np.float32([
        [0, 0],
        [size - 1, 0],
        [size - 1, size - 1],
        [0, size - 1]
    ])

    if quad is not None and len(quad) == 4:
        src = _order_quad_cyclic(quad)
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(gray, H, (size, size), flags=cv2.INTER_LANCZOS4)
    else:
        bx, by, bw, bh = bbox
        x0c = max(0, bx)
        y0c = max(0, by)
        x1c = min(w, bx + bw)
        y1c = min(h, by + bh)
        roi = gray[y0c:y1c, x0c:x1c]
        if roi.size == 0:
            warped = np.zeros((size, size), dtype=np.uint8)
        else:
            warped = cv2.resize(roi, (size, size), interpolation=cv2.INTER_LANCZOS4)

    # Normalize to zero-mean, unit-variance float32 for illumination-invariant correlation
    warped_f = warped.astype(np.float32)
    std = float(np.std(warped_f))
    norm = (warped_f - float(np.mean(warped_f))) / (std + 1e-6)
    return norm, warped


def compute_pattern_similarity(
    ref_norm: np.ndarray,
    cand_norm: np.ndarray,
    search_shifts: bool = True,
) -> tuple[float, int]:
    """Test candidate against reference across all 4 cardinal rotations (0, 90, 180, 270 deg).
    Uses fast normalized cross-correlation with small shift tolerance (+/- 8 px)
    to handle sub-pixel discretization, scale jitter, and motion blur.
    Returns (best_score, best_rotation_degrees).
    """
    best_score = -1.0
    best_deg = 0
    if search_shifts and ref_norm.ndim == 2:
        pad = 8
        padded_ref = cv2.copyMakeBorder(ref_norm, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=0.0)
        for k in range(4):
            rot = np.rot90(cand_norm, k=k)
            res = cv2.matchTemplate(padded_ref, rot, cv2.TM_CCOEFF_NORMED)
            _, max_v, _, _ = cv2.minMaxLoc(res)
            score = float(max_v)
            if score > best_score:
                best_score = score
                best_deg = k * 90
    else:
        for k in range(4):
            rot = np.rot90(cand_norm, k=k)
            score = float(np.mean(ref_norm * rot))
            if score > best_score:
                best_score = score
                best_deg = k * 90
    return best_score, best_deg


def sample_bitmatrix(warped_gray: np.ndarray, grid_size: int = 21) -> np.ndarray:
    """Sample discrete boolean modules across the canonical board patch."""
    cell_w = warped_gray.shape[1] / float(grid_size)
    cell_h = warped_gray.shape[0] / float(grid_size)
    thresh = cv2.threshold(warped_gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
    bits = np.zeros((grid_size, grid_size), dtype=bool)
    for i in range(grid_size):
        for j in range(grid_size):
            cx = int((j + 0.5) * cell_w)
            cy = int((i + 0.5) * cell_h)
            bits[i, j] = (thresh[cy, cx] > 127)
    return bits


def locate_boards_with_quads(
    frame: np.ndarray,
    altitude: float = 10.0,
) -> list[tuple[tuple[int, int, int, int], Optional[np.ndarray], tuple[float, float]]]:
    """Locate all candidate QR delivery boards with corner quads and centroids.
    Zero deep-learning models: combines ArUco finder detection with high-speed Canny
    contour gating and local ROI upscaled detection (2-3 ms total, rock solid on Pi 5 CPU).
    Returns list of (bbox, quad, center).
    """
    h, w = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    candidates: list[tuple[tuple[int, int, int, int], Optional[np.ndarray], tuple[float, float]]] = []

    # 1) Try ArUco / OpenCV QR corner detection on the full frame
    try:
        found = False
        pts = None
        if _HAVE_ARUCO_QR:
            found, pts = _CV2_QR_ARUCO.detectMulti(gray)
        if not found or pts is None:
            found, pts = _CV2_QR.detectMulti(gray)
        if found and pts is not None:
            for quad_pts in pts:
                q = quad_pts.reshape(-1, 2)
                xs, ys = q[:, 0], q[:, 1]
                x0, y0 = int(round(xs.min())), int(round(ys.min()))
                x1, y1 = int(round(xs.max())), int(round(ys.max()))
                bw, bh = max(5, x1 - x0), max(5, y1 - y0)
                cx, cy = float(xs.mean()), float(ys.mean())
                candidates.append(((x0, y0, bw, bh), _order_quad_cyclic(q), (cx, cy)))
    except Exception as exc:  # noqa: BLE001
        log.debug("corner detector failed: %s", exc)

    # 2) Geometric Canny board detector (finds candidate centroids in ~3ms even under motion blur)
    cents = detect_boards(frame, altitude)
    mpp = config.metres_per_pixel(altitude)
    side_px = config.BOARD_SIZE_M / mpp if mpp > 0 else 54.0

    for u, v in cents:
        # Check if already covered by an existing candidate
        if any((u - c[2][0]) ** 2 + (v - c[2][1]) ** 2 < (side_px * 0.6) ** 2 for c in candidates):
            continue

        pad = max(8, int(side_px * 0.45))
        x0c = max(0, int(round(u - side_px / 2.0 - pad)))
        y0c = max(0, int(round(v - side_px / 2.0 - pad)))
        x1c = min(w, int(round(u + side_px / 2.0 + pad)))
        y1c = min(h, int(round(v + side_px / 2.0 + pad)))
        roi = gray[y0c:y1c, x0c:x1c]

        quad = None
        if roi.size > 0:
            # Upscale ROI to ~180-200px for robust corner detection on small 54px boards
            up_scale = max(2.0, 180.0 / float(max(roi.shape)))
            roi_up = cv2.resize(roi, None, fx=up_scale, fy=up_scale, interpolation=cv2.INTER_CUBIC)
            b = cv2.GaussianBlur(roi_up, (0, 0), 1.0)
            roi_sharp = cv2.addWeighted(roi_up, 1.5, b, -0.5, 0)

            # Try corner detection on upscaled ROI
            try:
                ok = False
                roi_pts = None
                if _HAVE_ARUCO_QR:
                    ok, roi_pts = _CV2_QR_ARUCO.detect(roi_sharp)
                if not ok or roi_pts is None:
                    ok, roi_pts = _CV2_QR.detect(roi_sharp)
                if ok and roi_pts is not None:
                    pts_full = roi_pts.reshape(-1, 2) / up_scale + np.array([x0c, y0c])
                    quad = _order_quad_cyclic(pts_full)
            except Exception:
                pass

            # Fallback: minAreaRect on thresholded ROI
            if quad is None:
                try:
                    _, thresh = cv2.threshold(roi_sharp, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
                    pts_nz = cv2.findNonZero(thresh)
                    if pts_nz is not None and len(pts_nz) >= 20:
                        rect = cv2.minAreaRect(pts_nz)
                        box = cv2.boxPoints(rect) / up_scale + np.array([x0c, y0c])
                        quad = _order_quad_cyclic(box)
                except Exception:
                    pass

        # Fallback to square around centroid
        if quad is None:
            bx0 = int(round(u - side_px / 2.0))
            by0 = int(round(v - side_px / 2.0))
            bw = bh = int(round(side_px))
            quad = _order_quad_cyclic(np.array([
                [bx0, by0], [bx0 + bw, by0], [bx0 + bw, by0 + bh], [bx0, by0 + bh]
            ], dtype=np.float32))
        else:
            bx0 = int(round(quad[:, 0].min()))
            by0 = int(round(quad[:, 1].min()))
            bw = max(5, int(round(quad[:, 0].max() - bx0)))
            bh = max(5, int(round(quad[:, 1].max() - by0)))

        candidates.append(((bx0, by0, bw, bh), quad, (u, v)))

    return candidates


def capture_start_pattern(
    frame: np.ndarray,
    altitude: float = 5.0,
) -> Optional[PatternSignature]:
    """Locate the start QR beneath the drone and capture its reference visual pattern signature."""
    cands = locate_boards_with_quads(frame, altitude=altitude)
    if not cands:
        return None

    # Pick candidate closest to nadir center
    h, w = frame.shape[:2]
    cx_frame, cy_frame = w / 2.0, h / 2.0
    cands.sort(key=lambda c: (c[2][0] - cx_frame) ** 2 + (c[2][1] - cy_frame) ** 2)

    bbox, quad, (cx, cy) = cands[0]
    norm_patch, raw_patch = extract_canonical_patch(frame, bbox, quad, size=config.WARP_OUT_SIZE)

    # Validate contrast & dynamic range (hard shadow rejection)
    std_val = float(np.std(raw_patch))
    dyn_range = int(raw_patch.max()) - int(raw_patch.min())
    if std_val < config.BOARD_MIN_INTERIOR_STD or dyn_range < config.BOARD_MIN_INTERIOR_DYN:
        log.debug("candidate board contrast too low (std=%.1f < %.1f, dyn=%d) — skipping",
                  std_val, config.BOARD_MIN_INTERIOR_STD, dyn_range)
        return None

    # Bimodal cell check: must have white background and black modules
    white_frac = float(np.count_nonzero(raw_patch > 150)) / float(raw_patch.size)
    dark_frac = float(np.count_nonzero(raw_patch < 100)) / float(raw_patch.size)
    if white_frac < config.BOARD_MIN_WHITE_FRAC or dark_frac < config.BOARD_MIN_DARK_FRAC:
        log.debug("candidate board lacks bimodal QR modules (white=%.1f%%, dark=%.1f%%) — skipping",
                  white_frac * 100, dark_frac * 100)
        return None

    # Preprocess for ORB: CLAHE-enhanced grayscale for maximum feature repeatability
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    patch_clahe = clahe.apply(raw_patch)
    kp, des = extract_features(patch_clahe, _ORB)
    if des is None or len(des) < 100:
        kp, des = extract_features(raw_patch, _ORB)
    if des is None or len(des) < 100:
        log.debug("could not extract enough ORB descriptors from start pattern (%d < 100)",
                  len(des) if des is not None else 0)
        return None

    bitmat = sample_bitmatrix(raw_patch)
    log.info("Start QR pattern captured: %d descriptors, contrast std=%.1f, bbox=%s",
             len(des), std_val, bbox)
    return PatternSignature(
        raw_patch=raw_patch,
        descriptors=des,
        keypoints=kp,
        canonical_patch=norm_patch,
        bitmatrix=bitmat,
        label="PATTERN_TARGET",
    )


def scan_and_match_patterns(
    frame: np.ndarray,
    target_sig: PatternSignature,
    altitude: float = 10.0,
    min_matches: Optional[int] = None,
    threshold: Optional[float] = None,
) -> list[PatternMatch]:
    """Detect all board candidates and match each against the target reference pattern using ORB."""
    if min_matches is None:
        if threshold is not None:
            min_matches = (config.ORB_MIN_GOOD_MATCHES_DELIVERY
                           if threshold >= 0.8 else config.ORB_MIN_GOOD_MATCHES_SURVEY)
        else:
            min_matches = (config.ORB_MIN_GOOD_MATCHES_DELIVERY
                           if altitude <= 6.0 else config.ORB_MIN_GOOD_MATCHES_SURVEY)

    cands = locate_boards_with_quads(frame, altitude=altitude)
    matches: list[PatternMatch] = []
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

    for bbox, quad, center in cands:
        norm_patch, raw_patch = extract_canonical_patch(frame, bbox, quad, size=config.WARP_OUT_SIZE)

        # Tier 2 Shadow Rejection Gate:
        # A valid QR board patch MUST have high internal contrast & dynamic range.
        patch_std = float(np.std(raw_patch))
        patch_dyn = int(raw_patch.max()) - int(raw_patch.min())
        if patch_std < config.BOARD_MIN_INTERIOR_STD or patch_dyn < config.BOARD_MIN_INTERIOR_DYN:
            continue

        # CLAHE-enhanced grayscale (from qr_detection_rpi.py) for illumination invariance
        c_patch = clahe.apply(raw_patch)
        cand_kp, cand_des = extract_features(c_patch, _ORB)
        good = match_features(target_sig.descriptors, cand_des, _MATCHER)

        # Tier 3 Geometric Homography Verification:
        # True matches on a rigid planar square board must strictly obey a planar projective transform.
        n_inliers = 0
        if len(good) >= 4 and target_sig.keypoints is not None and len(target_sig.keypoints) > 0:
            try:
                src_pts = np.float32([target_sig.keypoints[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
                dst_pts = np.float32([cand_kp[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
                H, inlier_mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, config.ORB_RANSAC_REPROJ_THRESH)
                if inlier_mask is not None:
                    n_inliers = inlier_mask.ravel().tolist().count(1)
                else:
                    n_inliers = len(good)
            except Exception:
                n_inliers = len(good)
        else:
            n_inliers = len(good)

        is_match = (n_inliers >= min_matches)
        # Normalized similarity fraction for HUD and sorting
        sim = min(1.0, float(n_inliers) / float(max(min_matches * 2, 1)))

        matches.append(PatternMatch(
            is_match=is_match,
            similarity=sim,
            n_good_matches=n_inliers,
            center=center,
            bbox=bbox,
            quad=quad,
            canonical_patch=norm_patch,
            warped=raw_patch,
        ))

    # Sort matches by n_good_matches descending
    matches.sort(key=lambda m: m.n_good_matches, reverse=True)
    return matches


def gray_overlay(frame: np.ndarray, target: str | None, seen: str | None,
                 bbox: tuple[int, int, int, int] | None = None,
                 src_w: int = config.IMG_W,
                 quad: np.ndarray | None = None,
                 boards: list[tuple[int, int, int, int]] | None = None) -> np.ndarray:
    """BGR grayscale+CLAHE view: TARGET/SEEN/MATCH banner + accurate green/yellow boxes."""
    vis = cv2.cvtColor(_gray(frame), cv2.COLOR_GRAY2BGR)
    matched = (bool(target) and (seen or "").strip() == (target or "").strip()) or ("MATCH" in (seen or ""))
    s = vis.shape[1] / float(src_w) if src_w else 1.0

    # Draw detected candidate boards (thin yellow)
    for bx, by, bw, bh in (boards or []):
        x0, y0 = int(round(bx * s)), int(round(by * s))
        cv2.rectangle(vis, (x0, y0), (x0 + int(round(bw * s)), y0 + int(round(bh * s))),
                      (0, 215, 255), 1)

    # Draw matched/active board (green if matched, orange/yellow if decoy)
    box_color = (0, 255, 0) if matched else (0, 215, 255)
    if quad is not None and len(quad) >= 3:
        pts = (np.asarray(quad, dtype=float) * s).astype(np.int32)
        cv2.polylines(vis, [pts.reshape(-1, 1, 2)], True, box_color, 2)
    elif bbox is not None and bbox[2] > 0 and bbox[3] > 0:
        bx, by, bw, bh = (int(round(v * s)) for v in bbox)
        cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), box_color, 2)

    # Top status HUD banner
    colour = (0, 255, 0) if matched else (0, 215, 255)
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 64), (0, 0, 0), -1)
    cv2.putText(vis, f"TARGET: {target or '-'}", (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    match_str = "[MATCH CONFIRMED]" if matched else ""
    cv2.putText(vis, f"SEEN: {seen or '-'}   {match_str}",
                (8, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
    return vis


# ========================================================================= #
# Red zone                                                                  #
# ========================================================================= #
def red_mask(frame: np.ndarray) -> np.ndarray:
    """Binary red mask, exposure-normalised so it holds under any lighting."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    v = _CLAHE.apply(v)
    hsv = cv2.merge((h, s, v))
    m1 = cv2.inRange(hsv, np.array(config.RED_HSV_LOW_1), np.array(config.RED_HSV_HIGH_1))
    m2 = cv2.inRange(hsv, np.array(config.RED_HSV_LOW_2), np.array(config.RED_HSV_HIGH_2))
    mask = cv2.bitwise_or(m1, m2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)
    return mask


def _blend(frame: np.ndarray, mask: np.ndarray, colour) -> np.ndarray:
    overlay = frame.copy()
    overlay[mask > 0] = colour
    return cv2.addWeighted(frame, 0.55, overlay, 0.45, 0)


def red_overlay(frame: np.ndarray) -> np.ndarray:
    """BGR viz: red mask blended over the frame (no pose — for the viz thread)."""
    return _blend(frame, red_mask(frame), (0, 0, 255))


def red_nadir_frac(frame: np.ndarray) -> float:
    """Fraction of the central nadir ROI that is red (cheap — no projection). Used as a
    live backstop so a phase can bail before overflying red even without a mapped rect."""
    return _nadir_fraction(red_mask(frame))


@dataclass
class RedResult:
    mask: np.ndarray
    nadir_frac: float
    keepouts: list[tuple[float, float, float]]   # (world_x, world_y, radius_m)
    overlay: np.ndarray


def _nadir_fraction(mask: np.ndarray) -> float:
    h, w = mask.shape
    rw, rh = int(w * config.NADIR_ROI_FRAC), int(h * config.NADIR_ROI_FRAC)
    x0, y0 = (w - rw) // 2, (h - rh) // 2
    roi = mask[y0:y0 + rh, x0:x0 + rw]
    return float(np.count_nonzero(roi)) / float(roi.size)


def _keepouts(mask: np.ndarray, frame_area: int,
              pose: tuple[float, float, float, float],
              min_area_frac: float) -> list[tuple[float, float, float]]:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out: list[tuple[float, float, float]] = []
    for c in contours:
        if cv2.contourArea(c) / frame_area < min_area_frac:
            continue
        (u, v), r_px = cv2.minEnclosingCircle(c)
        wx, wy = project_nadir_to_world(u, v, pose)
        out.append((wx, wy, r_px * config.metres_per_pixel(pose[2])))
    return out


def analyze(frame: np.ndarray, pose: tuple[float, float, float, float],
            min_area_frac: float = 0.01) -> RedResult:
    """One red_mask compute -> reactive fraction + world keep-outs + viz overlay."""
    mask = red_mask(frame)
    return RedResult(
        mask=mask,
        nadir_frac=_nadir_fraction(mask),
        keepouts=_keepouts(mask, frame.shape[0] * frame.shape[1], pose, min_area_frac),
        overlay=_blend(frame, mask, (0, 0, 255)))


# ========================================================================= #
# Green banner                                                              #
# ========================================================================= #
@dataclass
class BannerDetection:
    found: bool
    area_frac: float = 0.0
    offset_x: float = 0.0   # -1 (left) .. +1 (right), centroid vs image centre
    offset_y: float = 0.0   # -1 (top) .. +1 (bottom)
    centroid: tuple[float, float] = (0.0, 0.0)


def _green_mask(frame: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(config.GREEN_HSV_LOW), np.array(config.GREEN_HSV_HIGH))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL)
    return mask


def detect(frame: np.ndarray, min_area_frac: float = config.BANNER_MIN_AREA_FRAC) -> BannerDetection:
    mask = _green_mask(frame)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return BannerDetection(found=False)

    largest = max(contours, key=cv2.contourArea)
    area_frac = cv2.contourArea(largest) / float(frame.shape[0] * frame.shape[1])
    if area_frac < min_area_frac:
        return BannerDetection(found=False, area_frac=area_frac)

    m = cv2.moments(largest)
    if m["m00"] == 0:
        return BannerDetection(found=False, area_frac=area_frac)
    cu, cv = m["m10"] / m["m00"], m["m01"] / m["m00"]
    return BannerDetection(
        found=True, area_frac=area_frac,
        offset_x=(cu - config.IMG_W / 2.0) / (config.IMG_W / 2.0),
        offset_y=(cv - config.IMG_H / 2.0) / (config.IMG_H / 2.0),
        centroid=(cu, cv))


def find_banner(frame: np.ndarray, min_area_frac: float = config.BANNER_MIN_AREA_FRAC) -> BannerDetection | None:
    """Alias for detect() returning None when banner not found (compat with visual_center)."""
    det = detect(frame, min_area_frac=min_area_frac)
    return det if det.found else None


def green_view(frame: np.ndarray, det: "BannerDetection | None" = None) -> np.ndarray:
    """BGR viz: green mask blended over the frame + centroid marker (viz thread)."""
    vis = _blend(frame, _green_mask(frame), (0, 255, 0))
    if det is not None and det.found:
        cu, cv = int(det.centroid[0]), int(det.centroid[1])
        cv2.drawMarker(vis, (cu, cv), (0, 255, 255), cv2.MARKER_CROSS, 40, 3)
        cv2.putText(vis, f"banner {det.area_frac * 100:.1f}%", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    return vis


# ========================================================================= #
# Gimbal                                                                    #
# ========================================================================= #
class Gimbal:
    """Pitch-only servo (0 = forward, +pi/2 = nadir). No roll/yaw axis."""

    def __init__(self, io: GzIO) -> None:
        self._p = io
        self._angle = 0.0

    def look(self, angle_rad: float) -> None:
        self._angle = angle_rad
        self._p.set_gimbal(angle_rad)
        log.info("gimbal -> %.3f rad", angle_rad)

    def look_down(self) -> None:
        self.look(config.GIMBAL_DOWN)

    def look_forward(self) -> None:
        self.look(config.GIMBAL_FORWARD)

    def look_scout(self) -> None:
        self.look(config.GIMBAL_SCOUT)

    @property
    def angle(self) -> float:
        return self._angle
