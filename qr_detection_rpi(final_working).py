#!/usr/bin/env python3
"""QR Code Visual Matcher – Lean & Fast for RPi 5 + IMX708 ArduCam."""

import cv2
import numpy as np
import subprocess
import time
import os
import sys
import argparse
import threading
import signal

# MAVLink -> QGroundControl logging (your mavlink_telemetry.py, same folder).
# Optional: the matcher still runs if the file or pymavlink is missing.
try:
    from mavlink_telemetry import (MavlinkTelemetry, SEVERITY_ALERT, SEVERITY_WARNING,
                                   SEVERITY_NOTICE, SEVERITY_INFO)
except ImportError as _telem_err:
    MavlinkTelemetry = None
    SEVERITY_ALERT, SEVERITY_WARNING, SEVERITY_NOTICE, SEVERITY_INFO = 1, 4, 5, 6
    print(f"[TELEM] mavlink_telemetry.py not importable ({_telem_err}); QGC logging off.", flush=True)

WIDTH             = 1280
HEIGHT            = 720
TARGET_FPS        = 30
READ_CHUNK        = 131072

WARP_SIZE         = 200
ORB_FEATURES      = 300
MATCH_RATIO       = 0.70
MIN_MATCHES       = 12       # decoys peak ~7, true target >=14 even when tiny
MIN_QR_AREA       = 1200
MAX_QR_AREA_FRAC  = 0.35     # reject "QRs" bigger than 35% of the frame (screen-border false hits)
BORDER_MARGIN     = 4        # reject quads touching the image edge
MIN_SIDE_RATIO    = 0.45     # shortest/longest side; a QR is roughly square even when tilted
CAPTURE_CONSEC    = 3        # consecutive detection runs required before locking the reference
DETECT_EVERY_N    = 1        # every frame we get; frames are always the newest one (see FrameGrabber)
COUNTDOWN_SECONDS = 5
FRAME_TIMEOUT     = 2.0      # s without a new camera frame before we just wait again
PERF_PRINT_EVERY  = 5.0      # s between [PERF] lines


def start_camera(extra_args=()):
    cmd = [
        "rpicam-vid", "-t", "0",
        "--width", str(WIDTH), "--height", str(HEIGHT),
        "--framerate", str(TARGET_FPS),
        "--codec", "mjpeg", "--nopreview", "--flush",   # --flush: no frame stuck in stdout buffer
        *extra_args, "-o", "-",
    ]
    # stderr goes to a log so a bad option / busy camera is visible instead of silently lost
    try:
        errlog = open("rpicam_vid.log", "wb")
    except OSError:
        errlog = subprocess.DEVNULL
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=errlog, bufsize=0)
    print(f"[CAM] rpicam-vid started ({WIDTH}x{HEIGHT} @ {TARGET_FPS}fps)"
          f"{' ' + ' '.join(extra_args) if extra_args else ''}.", flush=True)
    return proc


class FrameGrabber(threading.Thread):
    """Reads the camera pipe continuously in the background and keeps ONLY the newest frame.

    Why: the old loop took one frame per iteration from a growing byte buffer. When the
    loop is slower than the camera (always, on a Pi) and MJPEG frames are small, the
    buffer holds a growing backlog, so every frame is older than the last. The QR was
    "detected" seconds after the drone had flown past it. Here the loop always works on
    the newest frame and older ones are dropped.
    """

    def __init__(self, proc):
        super().__init__(daemon=True, name="FrameGrabber")
        self.proc = proc
        self._cond = threading.Condition()
        self._jpeg = None
        self._t = 0.0
        self._seq = 0
        self._last_seq = 0
        self.eof = False
        self.frames_in = 0          # total frames received from the camera

    def run(self):
        buf = bytearray()
        try:
            while True:
                chunk = self.proc.stdout.read(READ_CHUNK)
                if not chunk:
                    break
                buf.extend(chunk)
                newest = None
                while True:
                    s = buf.find(b"\xff\xd8")
                    if s == -1:
                        del buf[:-1]            # keep a possible split marker byte
                        break
                    e = buf.find(b"\xff\xd9", s + 2)
                    if e == -1:
                        if s > 0:
                            del buf[:s]
                        break
                    newest = bytes(buf[s:e + 2])
                    del buf[:e + 2]
                    self.frames_in += 1
                if newest is not None:
                    with self._cond:
                        self._jpeg, self._t = newest, time.time()
                        self._seq += 1
                        self._cond.notify_all()
        except (ValueError, OSError):
            pass
        finally:
            with self._cond:
                self.eof = True
                self._cond.notify_all()

    def get(self, timeout=1.0):
        """Wait for a frame newer than the last one returned -> (bgr_frame, arrival_time) or None."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != self._last_seq or self.eof, timeout)
            if self._seq == self._last_seq:
                return None                      # timeout, or stream ended with nothing new
            jpeg, t = self._jpeg, self._t
            self._last_seq = self._seq
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        return (frame, t) if frame is not None else None


def init_detector():
    # WeChat (needs opencv-contrib; API name differs between OpenCV versions)
    for ctor in (lambda: cv2.wechat_qrcode_WeChatQRCode(),
                 lambda: cv2.wechat_qrcode.WeChatQRCode()):
        try:
            wc = ctor()
            print("[INIT] Detector: WeChatQRCode", flush=True)
            return "wechat", wc
        except Exception:
            pass
    # Aruco-based detector (OpenCV >= 4.8): much better on small / rotated codes
    if hasattr(cv2, "QRCodeDetectorAruco"):
        print("[INIT] Detector: QRCodeDetectorAruco", flush=True)
        return "aruco", cv2.QRCodeDetectorAruco()
    print("[INIT] Detector: QRCodeDetector (fallback)", flush=True)
    return "opencv", cv2.QRCodeDetector()


_DST = np.array([[0, 0], [WARP_SIZE - 1, 0],
                 [WARP_SIZE - 1, WARP_SIZE - 1], [0, WARP_SIZE - 1]],
                dtype=np.float32)


def _multi(detector, img):
    try:
        ok, pts = detector.detectMulti(img)
    except cv2.error:
        return []
    if not ok or pts is None:
        return []
    return [p.reshape(-1, 2).astype(np.float32) for p in pts]


def _raw_detect(frame, detector_type, detector):
    """Single detection pass; returns list of 4x2 corner arrays (may be empty).

    Corner order is kept exactly as the detector reports it (QR-native order),
    so every warped crop has the same canonical orientation.
    """
    if detector_type == "wechat":
        try:
            _, pts = detector.detectAndDecode(frame)
        except Exception:
            return []
        if pts is None or len(pts) == 0:   # NOT `if pts` - ambiguous for ndarray
            return []
        return [np.asarray(p).reshape(-1, 2).astype(np.float32) for p in pts]

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found = _multi(detector, gray)
    if found or detector_type != "aruco":
        return found
    # Small / distant code: retry at 2x and map the corners back
    up = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    return [p / 2.0 for p in _multi(detector, up)]


def _valid_quad(raw, frame_shape):
    """Sanity-check a detected quad so full-screen / edge / skinny shapes are dropped."""
    h_f, w_f = frame_shape[:2]
    area = cv2.contourArea(raw)
    if area < MIN_QR_AREA or area > MAX_QR_AREA_FRAC * w_f * h_f:
        return False
    if (raw[:, 0].min() <= BORDER_MARGIN or raw[:, 0].max() >= w_f - 1 - BORDER_MARGIN or
            raw[:, 1].min() <= BORDER_MARGIN or raw[:, 1].max() >= h_f - 1 - BORDER_MARGIN):
        return False
    if not cv2.isContourConvex(raw.reshape(-1, 1, 2)):
        return False
    sides = np.linalg.norm(raw - np.roll(raw, -1, axis=0), axis=1)
    if sides.max() <= 0 or sides.min() / sides.max() < MIN_SIDE_RATIO:
        return False
    return True


def detect_qrs(frame, detector_type, detector, need_warp: bool = True):
    points_list = _raw_detect(frame, detector_type, detector)

    if not points_list:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 175, 255, cv2.THRESH_BINARY)
        cnts, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        candidates = []
        for c in cnts:
            a = cv2.contourArea(c)
            if 600 < a < 60000:
                x, y, w, h = cv2.boundingRect(c)
                ar = w / float(h)
                if 0.45 < ar < 2.2:
                    candidates.append((a, x, y, w, h))

        candidates.sort(reverse=True)
        h_f, w_f = frame.shape[:2]

        for _, x, y, w, h in candidates[:2]:
            pad = int(max(w, h) * 0.15)
            x1 = max(0, x - pad)
            y1 = max(0, y - pad)
            x2 = min(w_f, x + w + pad)
            y2 = min(h_f, y + h + pad)
            crop = frame[y1:y2, x1:x2]

            pts_crop = _raw_detect(crop, detector_type, detector)
            if pts_crop:
                for raw in pts_crop:
                    raw = raw.reshape(-1, 2).astype(np.float32)
                    raw[:, 0] += x1
                    raw[:, 1] += y1
                    points_list.append(raw)
                break

    results = []
    for raw in points_list:
        raw = raw.reshape(-1, 2).astype(np.float32)
        if len(raw) != 4:
            continue
        if not _valid_quad(raw, frame.shape):
            continue
        ordered = raw

        if need_warp:
            M_warp = cv2.getPerspectiveTransform(ordered, _DST)
            warped = cv2.warpPerspective(frame, M_warp, (WARP_SIZE, WARP_SIZE))
        else:
            warped = None

        entry = {'pts': ordered}
        if warped is not None:
            entry['warped'] = warped
        results.append(entry)

    return results


def get_descriptors(gray_crop, orb):
    kp, des = orb.detectAndCompute(gray_crop, None)
    return kp, des


def count_matches(kp_ref, des_ref, kp_query, des_query, matcher):
    if des_ref is None or des_query is None:
        return 0
    if len(des_ref) < 4 or len(des_query) < 4:
        return 0
    try:
        pairs = matcher.knnMatch(des_ref, des_query, k=2)
    except cv2.error:
        return 0

    good = [p[0] for p in pairs
            if len(p) == 2 and p[0].distance < MATCH_RATIO * p[1].distance]
    if len(good) < 4:
        return 0

    src_pts = np.float32([kp_ref[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
    dst_pts = np.float32([kp_query[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)

    try:
        H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
        if H is None or mask is None:
            return 0
        return int(mask.sum())
    except cv2.error:
        return 0


# ──────────────────────────────────────────────────────────────────
# MAIN
# ──────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", type=str, default="", help="Offline video file path")
    parser.add_argument("--flip", action="store_true", help="Force 180° flip on video")
    parser.add_argument("--show", dest="show", action="store_true", help="Show cv2.imshow window")
    parser.add_argument("--output", type=str, default="",
                        help="Annotated video path (.mp4). Default with the camera: "
                             "qr_video_<date>_<time>.mp4 next to this script.")
    parser.add_argument("--no-record", action="store_true", help="Do not record video")
    parser.add_argument("--mavlink-port", type=str, default=None,
                        help="MAVLink port for QGC logs, e.g. /dev/ttyACM0, /dev/ttyAMA0 or udpout:127.0.0.1:14550. "
                             "Default: /dev/ttyACM0 with the camera, disabled with --video. 'none' disables.")
    parser.add_argument("--mavlink-baud", type=int, default=115200,
                        help="115200 for direct USB, 57600 for a telemetry radio")
    parser.add_argument("--shutter", type=int, default=0,
                        help="Fixed exposure in microseconds (e.g. 4000 = 1/250 s). Short = less motion blur "
                             "but darker; add --gain if the image gets too dark. 0 = camera auto.")
    parser.add_argument("--gain", type=float, default=0.0,
                        help="Fixed analogue gain (e.g. 4.0); used with --shutter. 0 = auto.")
    parser.add_argument("--lens-position", type=float, default=None,
                        help="Lock IMX708 focus (dioptres = 1/distance_m, e.g. 0.5 for 2 m). "
                             "Stops autofocus hunting blur during flight. Default: continuous autofocus.")
    args = parser.parse_args()

    # Record by default when running on the camera, into the folder this script lives in.
    if not args.output and not args.video and not args.no_record:
        args.output = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   time.strftime("qr_video_%Y%m%d_%H%M%S.mp4"))
    # A stop signal (systemd stop, `kill`) must still close the video properly.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))

    print("=" * 56, flush=True)
    print("  QR Drone Visual Matcher (Lean Mode)", flush=True)
    print("=" * 56, flush=True)

    det_type, detector = init_detector()
    orb     = cv2.ORB_create(nfeatures=ORB_FEATURES)
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)

    # ── MAVLink telemetry (logs show up in QGC's Messages / HUD) ──
    mav_port = args.mavlink_port
    if mav_port is None:
        mav_port = "" if args.video else "/dev/ttyACM0"
    telem = None
    if MavlinkTelemetry is not None and mav_port and mav_port.lower() != "none":
        telem = MavlinkTelemetry(port=mav_port, baudrate=args.mavlink_baud)

    def tx(text, severity=SEVERITY_INFO):
        """Send a short log line to QGC (STATUSTEXT is limited to 50 bytes)."""
        if telem is not None:
            telem.send_status(text, severity)

    tx("QR matcher online", SEVERITY_NOTICE)

    video_cap    = None
    video_writer = None
    camera_proc  = None
    grabber      = None

    if args.video:
        video_cap = cv2.VideoCapture(args.video)
        if not video_cap.isOpened():
            print(f"[ERROR] Cannot open: {args.video}", flush=True)
            sys.exit(1)
        print(f"[VIDEO] {args.video}", flush=True)
    else:
        cam_extra = []
        if args.shutter > 0:
            cam_extra += ["--shutter", str(args.shutter)]
        if args.gain > 0:
            cam_extra += ["--gain", str(args.gain)]
        if args.lens_position is not None:
            cam_extra += ["--autofocus-mode", "manual", "--lens-position", str(args.lens_position)]
        camera_proc = start_camera(cam_extra)
        grabber = FrameGrabber(camera_proc)
        grabber.start()

    if args.output:
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        if video_cap is not None:
            vw = int(video_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            vh = int(video_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            vfps = video_cap.get(cv2.CAP_PROP_FPS) or TARGET_FPS
        else:
            vw, vh, vfps = WIDTH, HEIGHT, TARGET_FPS
        video_writer = cv2.VideoWriter(args.output, fourcc, vfps, (vw, vh))
        if not video_writer.isOpened():
            print(f"[OUTPUT] ERROR: cannot write {args.output} (folder missing or no permission). "
                  "Continuing WITHOUT recording.", flush=True)
            tx("QR video rec FAILED", SEVERITY_WARNING)
            video_writer = None
        print(f"[OUTPUT] Saving annotated video to: {args.output} ({vw}x{vh} @ {vfps:.1f}fps)", flush=True)

    phase          = "CAPTURE"
    ref_kp         = None
    ref_des        = None
    countdown_end  = 0.0
    last_sec       = -1
    last_verdict   = None
    frame_count    = 0
    capture_hits   = 0
    last_write_t   = None
    last_named_t   = 0.0
    prev_has_match = False
    last_alert_t   = 0.0
    last_info_t    = 0.0
    tel_match      = 0.0     # 1.0 while the target is visible
    tel_best       = 0.0     # best inlier count among visible QRs
    detected_qrs   = []
    frames_done    = 0       # frames actually processed (camera frames in between are dropped)
    perf_t         = time.time()
    perf_done0     = 0
    perf_cam0      = 0
    proc_fps       = 0.0
    cam_fps        = 0.0
    lat_ms         = 0.0     # camera-frame arrival -> result, smoothed

    print("\n[READY] Point at reference QR to lock fingerprint.\n", flush=True)

    try:
        while True:
            # ── Read frame ──────────────────────────────────────────
            if video_cap is not None:
                ret, frame = video_cap.read()
                if not ret:
                    print("\n[VIDEO] End of stream.", flush=True)
                    break
                if args.flip:
                    frame = cv2.flip(frame, -1)
                frame_t = time.time()
            else:
                got = grabber.get(timeout=FRAME_TIMEOUT)      # always the NEWEST camera frame
                if got is None:
                    if grabber.eof:
                        print("\n[CAM] Camera stream ended (see rpicam_vid.log).", flush=True)
                        tx("QR cam stream lost!", SEVERITY_ALERT)
                        break
                    continue
                frame, frame_t = got
                frame = cv2.flip(frame, -1)

            frame_count += 1
            now = time.time()
            frames_done += 1

            # ── QR Detection (throttled) ────────────────────────────
            ran_detect = (frame_count % DETECT_EVERY_N == 0)
            if ran_detect:
                need_warp    = (phase in ("CAPTURE", "MATCHING"))
                detected_qrs = detect_qrs(
                    frame, det_type, detector,
                    need_warp=need_warp,
                )

            # ── Phase 1: CAPTURE ────────────────────────────────────
            # Only lock after the QR is seen in CAPTURE_CONSEC consecutive detection runs,
            # so a single-frame false hit can never become the reference.
            if phase == "CAPTURE" and ran_detect:
                capture_hits = capture_hits + 1 if detected_qrs else 0
                if capture_hits >= CAPTURE_CONSEC:
                    ref_qr = detected_qrs[0]
                    warped = ref_qr.get('warped')
                    if warped is not None:
                        gray_crop = cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY)
                        kp, des = get_descriptors(gray_crop, orb)
                        if des is not None and len(des) >= 20:
                            ref_kp        = kp
                            ref_des       = des
                            phase         = "COUNTDOWN"
                            countdown_end = now + COUNTDOWN_SECONDS
                            last_sec      = COUNTDOWN_SECONDS
                            print(f"[CAPTURE] Reference QR locked! ({len(des)} descriptors)", flush=True)
                            print(f"[COUNTDOWN] Matching starts in {COUNTDOWN_SECONDS}s...", flush=True)
                            tx(f"QR ref locked, matching in {COUNTDOWN_SECONDS}s", SEVERITY_NOTICE)
                        else:
                            capture_hits = 0

            # ── Phase 2: COUNTDOWN ──────────────────────────────────
            elif phase == "COUNTDOWN":
                remain   = max(0.0, countdown_end - now)
                curr_sec = int(np.ceil(remain))
                if curr_sec != last_sec and curr_sec > 0:
                    print(f"[COUNTDOWN] {curr_sec}s...", flush=True)
                    last_sec = curr_sec
                if remain <= 0.0:
                    phase        = "MATCHING"
                    last_verdict = None
                    detected_qrs = []   # countdown detections carry no warped crop; wait for fresh ones
                    print("\n[MATCHING] Active – evaluating all visible QRs.\n", flush=True)
                    tx("QR matching ACTIVE", SEVERITY_NOTICE)

            # ── Phase 3: MATCHING ───────────────────────────────────
            elif phase == "MATCHING":
                if detected_qrs and ref_des is not None:
                    matched_info = []
                    evaluations  = []

                    for idx, qr in enumerate(detected_qrs):
                        warped = qr.get('warped')
                        if warped is None:
                            continue
                        gray_crop = cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY)
                        curr_kp, curr_des = get_descriptors(gray_crop, orb)
                        n         = count_matches(ref_kp, ref_des, curr_kp, curr_des, matcher)
                        is_match  = n >= MIN_MATCHES
                        qr['is_match'] = is_match
                        qr['matches']  = n
                        cx = int(qr['pts'][:, 0].mean())
                        cy = int(qr['pts'][:, 1].mean())
                        evaluations.append((idx + 1, n, is_match, cx, cy))
                        if is_match:
                            matched_info.append((idx + 1, n, cx, cy))

                    has_match       = bool(matched_info)
                    tel_match       = 1.0 if has_match else 0.0
                    tel_best        = float(max((e[1] for e in evaluations), default=0))

                    # QGC log: own rate limit (console state flips whenever detection order does).
                    #  - ALERT on "target appeared", then a reminder at most every 3 s while visible
                    #  - INFO on "target lost / only other QRs", at most every 3 s
                    if has_match:
                        if (not prev_has_match) or now - last_alert_t >= 3.0:
                            m0 = max(matched_info, key=lambda m: m[1])
                            tx(f"TARGET QR FOUND x={m0[2]} y={m0[3]} m={m0[1]}", SEVERITY_ALERT)
                            last_alert_t = now
                    elif evaluations and (prev_has_match or now - last_info_t >= 3.0):
                        tx(f"{len(evaluations)} QR seen, no match (best {int(tel_best)})", SEVERITY_INFO)
                        last_info_t = now
                    prev_has_match = has_match

                    state_signature = (has_match, tuple(m[0] for m in matched_info), len(detected_qrs))

                    if state_signature != last_verdict:
                        if has_match:
                            details = ", ".join(f"QR#{m[0]} at ({m[2]},{m[3]}) [{m[1]}/{MIN_MATCHES}]"
                                                for m in matched_info)
                            print(f"[MATCH] >>> TARGET QR FOUND! {details} (of {len(detected_qrs)}) <<<", flush=True)
                        else:
                            summary = ", ".join(f"QR#{e[0]}@({e[3]},{e[4]}):{e[1]}/{MIN_MATCHES}"
                                                for e in evaluations)
                            print(f"[MATCH] {len(detected_qrs)} QR(s) – ALL DIFFERENT: [{summary}]", flush=True)
                        last_verdict = state_signature
                else:
                    tel_match, tel_best = 0.0, 0.0
                    prev_has_match = False
                    if last_verdict is not None:
                        print("[SEARCH] No QR codes in frame.", flush=True)
                        tx("QR search: none in view", SEVERITY_INFO)
                        last_verdict = None

            # ── Performance monitor: tells you if the Pi keeps up with the flight speed ──
            lat_ms = 0.9 * lat_ms + 0.1 * (time.time() - frame_t) * 1000.0
            if now - perf_t >= PERF_PRINT_EVERY:
                dt = now - perf_t
                proc_fps = (frames_done - perf_done0) / dt
                cam_fps = ((grabber.frames_in - perf_cam0) / dt) if grabber else 0.0
                perf_t, perf_done0 = now, frames_done
                perf_cam0 = grabber.frames_in if grabber else 0
                print(f"[PERF] processed {proc_fps:.1f} fps"
                      f"{f' of {cam_fps:.0f} fps camera' if grabber else ''}"
                      f" | latency {lat_ms:.0f} ms", flush=True)

            # ── Numeric telemetry for QGC (2 Hz, shows in MAVLink Inspector) ──
            if telem is not None and now - last_named_t >= 0.5:
                last_named_t = now
                telem.send_named_value("QR_FPS", proc_fps)
                telem.send_named_value("QR_LAT", lat_ms)
                telem.send_named_value("QR_PHASE", {"CAPTURE": 0, "COUNTDOWN": 1, "MATCHING": 2}[phase])
                telem.send_named_value("QR_CNT", len(detected_qrs))
                telem.send_named_value("QR_MATCH", tel_match)
                telem.send_named_value("QR_BEST", tel_best)

            # ── Optional GUI / Video Output ─────────────────────────
            if args.show or video_writer is not None:
                disp = frame.copy()
                for qr in detected_qrs:
                    pts = qr['pts'].astype(np.int32)
                    if phase == "MATCHING":
                        is_m = qr.get('is_match', False)
                        n_m  = qr.get('matches', 0)
                        color = (0, 255, 0) if is_m else (0, 0, 255)
                        tag   = f"TARGET [{n_m}/{MIN_MATCHES}]" if is_m else f"DIFF [{n_m}/{MIN_MATCHES}]"
                    else:
                        color = (0, 255, 255)
                        tag   = "QR LOCKED" if phase == "COUNTDOWN" else "QR"

                    cv2.polylines(disp, [pts], True, color, 3)
                    top_pt = pts[np.argmin(pts[:, 1])]
                    cv2.putText(disp, tag, (max(10, top_pt[0] - 20), max(25, top_pt[1] - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 3)
                    cv2.putText(disp, tag, (max(10, top_pt[0] - 20), max(25, top_pt[1] - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)

                phase_label = phase if phase != "COUNTDOWN" else \
                    f"COUNTDOWN {int(np.ceil(max(0.0, countdown_end - now)))}s"
                cv2.putText(disp, phase_label, (12, 35),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
                cv2.putText(disp, phase_label, (12, 35),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)

                if video_writer is not None:
                    # Camera mode: the loop runs slower than TARGET_FPS, so repeat each frame
                    # for the real time it covered -> playback is 1.0x, not fast-forward.
                    # (Video-file mode: one write per source frame already keeps timing.)
                    if video_cap is None:
                        reps = 1 if last_write_t is None else \
                            max(1, int(round((now - last_write_t) * TARGET_FPS)))
                        reps = min(reps, TARGET_FPS)   # cap a stall at 1 s
                        last_write_t = now
                    else:
                        reps = 1
                    for _ in range(reps):
                        video_writer.write(disp)

                if args.show:
                    cv2.imshow("QR Matcher", disp)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        print("\n[STOP] Quit by user.", flush=True)
                        break

    except KeyboardInterrupt:
        print("\n[STOP] Interrupted.", flush=True)
    finally:
        tx("QR matcher stopped", SEVERITY_NOTICE)
        if telem is not None:
            time.sleep(0.3)          # let the sender thread flush the last message
            telem.close()
        if camera_proc:
            camera_proc.terminate()
            camera_proc.wait()
        if grabber:
            grabber.join(timeout=1.0)
        if video_cap:
            video_cap.release()
        if video_writer:
            video_writer.release()
        if args.show:
            cv2.destroyAllWindows()
        print("[SHUTDOWN] Done.", flush=True)


if __name__ == "__main__":
    main()