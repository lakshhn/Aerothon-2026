#!/usr/bin/env python3
"""Randomize the arena's QR boards before each sim launch (run by run_arena.sh).

Two jobs, both **sim-authoring only** — this writes nothing the drone's mission script
reads, so the autonomy still has to *see* the start QR, learn its value, and find the
matching board itself:

1. **Distinct values** — the four delivery boards (qr_a..qr_d) get four *different*
   random codes; one board is chosen at random as the target and the start QR is
   rendered with that same code (start == target; all decoys distinct). Clean QR PNGs
   are written to ``models/qr_boards/materials/textures/`` (this also replaces the old
   malformed ``qr_b.png``).
2. **Moving target** — every delivery board is dropped at a fresh random position inside
   the delivery area, outside the red zone + clearance, non-overlapping. So the target
   board (and the decoys) move every run. The ``start_qr`` board stays near the spawn so
   the drone scans it on takeoff. Only the delivery boards' ``<pose>`` entries in
   ``models/qr_boards/model.sdf`` are rewritten.

Falls back gracefully (non-zero exit, but run_arena.sh ignores it) if a QR library is
unavailable, leaving the existing textures/poses in place.

Usage:  python3 tools/randomize_world.py [--arena <worldofgz dir>] [--seed N]
"""

from __future__ import annotations

import argparse
import os
import random
import re
import string
import sys

# Delivery-zone corners + red zone are properties of the WORLD we are authoring here
# (not mission knowledge). Kept local to this sim tool.
DELIVERY = (-20.0, 20.0, 0.0, 30.0)        # x_min, x_max, y_min, y_max
RED_RECT = (-4.0, 4.0, 12.0, 18.0)         # x0, x1, y0, y1 (center (0,15) size 8x6)
RED_CLEARANCE = 2.5
WALL_MARGIN = 3.0                          # keep boards this far inside the walls
MIN_SEP = 4.0                              # min distance between board centres
BOARDS = ("qr_a", "qr_b", "qr_c", "qr_d")  # delivery boards (start_qr stays put)
QR_PX = 1000


def _make_code(existing: set[str]) -> str:
    while True:
        code = "".join(random.choices(string.ascii_lowercase, k=3))
        if code not in existing:
            existing.add(code)
            return code


def _render_qr(code: str = "", path: str = "", mask_pattern: int | None = None) -> None:
    """Write a clean high-contrast QR PNG (qrcode lib, cv2 fallback)."""
    try:
        import qrcode  # type: ignore
        if mask_pattern is not None:
            qr = qrcode.QRCode(version=1, box_size=20, border=4, mask_pattern=mask_pattern)
            qr.add_data(code)
            qr.make(fit=False)
            img = qr.make_image().convert("RGB")
        else:
            img = qrcode.make(code, border=4, box_size=20).convert("RGB")
        img = img.resize((QR_PX, QR_PX))
        img.save(path)
        return
    except Exception:  # noqa: BLE001 - fall through to OpenCV
        pass
    import cv2  # noqa: WPS433
    enc = cv2.QRCodeEncoder.create()
    qr = enc.encode(code)                         # small binary image
    qr = cv2.resize(qr, (QR_PX, QR_PX), interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(path, cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR) if qr.ndim == 2 else qr)


def _in_red(x: float, y: float) -> bool:
    x0, x1, y0, y1 = RED_RECT
    return (x0 - RED_CLEARANCE <= x <= x1 + RED_CLEARANCE
            and y0 - RED_CLEARANCE <= y <= y1 + RED_CLEARANCE)


def _random_poses(n: int) -> list[tuple[float, float]]:
    x_min, x_max, y_min, y_max = DELIVERY
    placed: list[tuple[float, float]] = []
    tries = 0
    while len(placed) < n and tries < 10000:
        tries += 1
        x = random.uniform(x_min + WALL_MARGIN, x_max - WALL_MARGIN)
        y = random.uniform(y_min + WALL_MARGIN, y_max - WALL_MARGIN)
        if _in_red(x, y):
            continue
        if any((x - px) ** 2 + (y - py) ** 2 < MIN_SEP ** 2 for px, py in placed):
            continue
        placed.append((round(x, 2), round(y, 2)))
    if len(placed) < n:
        raise RuntimeError("could not place all boards without overlap")
    return placed


def _rewrite_pose(sdf: str, link: str, x: float, y: float) -> str:
    pat = re.compile(r'(<link name="%s">.*?<pose>)([^<]*)(</pose>)' % re.escape(link),
                     re.DOTALL)
    new, n = pat.subn(r"\g<1>%g %g 0.01 0 0 0\g<3>" % (x, y), sdf, count=1)
    if n != 1:
        raise RuntimeError("link '%s' <pose> not found in model.sdf" % link)
    return new


def main() -> int:
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("--arena", default=here, help="worldofgz directory")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--with-string-codes", action="store_true",
                    help="Encode random 3-letter strings instead of blank/empty QR data")
    ap.add_argument("--identical-patterns", action="store_true",
                    help="Use identical blank pattern for all boards instead of distinct mask patterns")
    args = ap.parse_args()
    if args.seed is not None:
        random.seed(args.seed)

    tex = os.path.join(args.arena, "models/qr_boards/materials/textures")
    sdf_path = os.path.join(args.arena, "models/qr_boards/model.sdf")

    if args.with_string_codes:
        # Legacy mode: distinct 3-letter string codes
        used: set[str] = set()
        codes = {b: _make_code(used) for b in BOARDS}
        target_board = random.choice(BOARDS)
        target_code = codes[target_board]
        for b in BOARDS:
            _render_qr(codes[b], os.path.join(tex, f"{b}.png"))
        _render_qr(target_code, os.path.join(tex, "start_qr.png"))
        mode_desc = "target=%s value=%r; decoys: %s" % (
            target_board, target_code, {b: codes[b] for b in BOARDS if b != target_board}
        )
    elif args.identical_patterns:
        # All QRs rendered with identical pattern (no data / string value)
        target_board = random.choice(BOARDS)
        for b in BOARDS:
            _render_qr("", os.path.join(tex, f"{b}.png"))
        _render_qr("", os.path.join(tex, "start_qr.png"))
        mode_desc = "pattern recognition (identical QRs without any data/string value)"
    else:
        # Default: Distinct visual mask patterns with NO data/string value (empty string payload)
        masks = [0, 1, 2, 3]
        random.shuffle(masks)
        target_board = random.choice(BOARDS)
        target_mask = masks[0]
        board_masks = {target_board: target_mask}
        decoy_masks = masks[1:]
        decoys = [b for b in BOARDS if b != target_board]
        for b, m in zip(decoys, decoy_masks):
            board_masks[b] = m
        for b in BOARDS:
            _render_qr("", os.path.join(tex, f"{b}.png"), mask_pattern=board_masks[b])
        _render_qr("", os.path.join(tex, "start_qr.png"), mask_pattern=target_mask)
        mode_desc = "pattern recognition (distinct masks, no data/string value): target=%s (mask %d)" % (
            target_board, target_mask
        )

    # Randomize delivery board poses; rewrite model.sdf.
    poses = _random_poses(len(BOARDS))
    with open(sdf_path, "r", encoding="utf-8") as f:
        sdf = f.read()
    for b, (x, y) in zip(BOARDS, poses):
        sdf = _rewrite_pose(sdf, b, x, y)
    with open(sdf_path, "w", encoding="utf-8") as f:
        f.write(sdf)

    print("[randomize_world] %s at %s"
          % (mode_desc, dict(zip(BOARDS, poses))[target_board]))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:  # noqa: BLE001
        print("[randomize_world] skipped: %s" % exc, file=sys.stderr)
        sys.exit(1)
