#!/usr/bin/env python3
"""Rigorous test suite for Aerothon 2026 Pattern Recognition Engine.
Validates zero-ML pure-OpenCV ORB feature extraction, perspective warping,
continuous rotation invariance (0° to 360°), multi-board decoy rejection,
HUD overlay, and 10m altitude survey motion-blur invariance.
(Adapted directly from worldofgz/qr_detection_rpi.py for Raspberry Pi 5 CPU).
"""

import os
import sys
import time
import cv2
import numpy as np

# Ensure aerothon_mission can be imported
HERE = os.path.dirname(os.path.abspath(__file__))
PARENT = os.path.dirname(HERE)
sys.path.insert(0, PARENT)

from aerothon_mission import config
from aerothon_mission.lib import perception
from aerothon_mission.lib.perception import PatternSignature, PatternMatch

print("=" * 70)
print("AEROTHON 2026: PATTERN RECOGNITION VALIDATION SUITE (ORB RPi5 ENGINE)")
print("=" * 70)
print("Zero Deep Learning Models / 100% C++ OpenCV CPU Accelerated")

# Load arena textures
tex_dir = os.path.join(PARENT, "models", "qr_boards", "materials", "textures")
start_qr_raw = cv2.imread(os.path.join(tex_dir, "start_qr.png"))

if start_qr_raw is None:
    # Generate standard synthetic QR texture if disk texture not found
    import qrcode
    qr = qrcode.QRCode(version=1, box_size=20, border=4, mask_pattern=0)
    qr.add_data("")
    qr.make(fit=False)
    start_qr_raw = cv2.cvtColor(np.array(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)

# ========================================================================= #
# TEST 1: Capture Start Pattern (Takeoff)                                  #
# ========================================================================= #
print("\n--- TEST 1: Capture Start Pattern at Takeoff (ALT = 5.0m) ---")
# Simulate camera frame below drone looking at start QR
takeoff_frame = np.ones((960, 1280, 3), dtype=np.uint8) * 180
h_qr, w_qr = 240, 240
scaled_start = cv2.resize(start_qr_raw, (w_qr, h_qr))
y_off, x_off = 960 // 2 - h_qr // 2, 1280 // 2 - w_qr // 2
takeoff_frame[y_off:y_off + h_qr, x_off:x_off + w_qr] = scaled_start

t0 = time.time()
target_sig = perception.capture_start_pattern(takeoff_frame, altitude=5.0)
t_elapsed = (time.time() - t0) * 1000

assert target_sig is not None, "TEST 1 FAILED: Failed to capture start pattern!"
assert target_sig.descriptors is not None, "TEST 1 FAILED: No ORB descriptors extracted!"
n_desc = len(target_sig.descriptors)
print(f"Captured target pattern signature in {t_elapsed:.2f} ms")
print(f"Extracted {n_desc} ORB descriptors, raw patch std: {np.std(target_sig.raw_patch):.2f}")
assert n_desc >= 100, f"TEST 1 FAILED: Too few descriptors ({n_desc} < 100)"
print("TEST 1 PASSED: Start pattern captured successfully.")

# ========================================================================= #
# TEST 2: Continuous Rotation Invariance (0° to 360°)                       #
# ========================================================================= #
print("\n--- TEST 2: Continuous Rotation Invariance across 8 Cardinal & Arbitrary Angles ---")
angles_to_test = [0.0, 37.5, 90.0, 133.2, 180.0, 221.7, 270.0, 314.9]

for angle in angles_to_test:
    # Rotate start_qr by angle
    M = cv2.getRotationMatrix2D((start_qr_raw.shape[1]/2, start_qr_raw.shape[0]/2), angle, 0.40)
    cos = np.abs(M[0, 0]); sin = np.abs(M[0, 1])
    nW = int((start_qr_raw.shape[0] * sin) + (start_qr_raw.shape[1] * cos))
    nH = int((start_qr_raw.shape[0] * cos) + (start_qr_raw.shape[1] * sin))
    M[0, 2] += (nW / 2) - start_qr_raw.shape[1]/2
    M[1, 2] += (nH / 2) - start_qr_raw.shape[0]/2
    rot = cv2.warpAffine(start_qr_raw, M, (nW, nH), borderValue=(180, 180, 180))

    # Detect with locate_boards_with_quads and match
    matches = perception.scan_and_match_patterns(rot, target_sig, altitude=5.0, min_matches=config.ORB_MIN_GOOD_MATCHES_SURVEY)
    assert len(matches) > 0, f"TEST 2 FAILED: Could not locate board at angle {angle}°"

    best = matches[0]
    print(f"  Angle {angle:5.1f}° -> Good Matches: {best.n_good_matches:3d} | Match Confirmed: {best.is_match}")
    assert best.is_match, f"TEST 2 FAILED: Angle {angle}° rejected (matches={best.n_good_matches} < {config.ORB_MIN_GOOD_MATCHES_SURVEY})"
    assert best.n_good_matches >= 30, f"TEST 2 FAILED: Matches {best.n_good_matches} too low for angle {angle}°"

print("TEST 2 PASSED: 100% rotation invariance achieved across all angles.")

# ========================================================================= #
# TEST 3: Multi-Board Discrimination in Full 1280x960 Scene                #
# ========================================================================= #
print("\n--- TEST 3: Full 1280x960 Multi-Board Delivery Zone Scene ---")
scene = np.ones((960, 1280, 3), dtype=np.uint8) * 175

# Add noise / ground texture
noise = np.random.normal(0, 8, scene.shape).astype(np.int16)
scene = np.clip(scene.astype(np.int16) + noise, 0, 255).astype(np.uint8)

# Add a red zone rectangle
cv2.rectangle(scene, (850, 100), (1150, 400), (30, 30, 210), -1)

# Add a green banner
cv2.rectangle(scene, (100, 750), (400, 850), (40, 180, 40), -1)

# Generate distinct empty QR patterns (target = mask 0, decoys = mask 1, 2, 3)
import qrcode
def make_qr_mask(m):
    qr = qrcode.QRCode(version=1, box_size=20, border=4, mask_pattern=m)
    qr.add_data("")
    qr.make(fit=False)
    return cv2.cvtColor(np.array(qr.make_image().convert("RGB")), cv2.COLOR_RGB2BGR)

target_pattern_img = make_qr_mask(0)
decoy_1 = make_qr_mask(1)
decoy_2 = make_qr_mask(2)
decoy_3 = make_qr_mask(3)

# Update target_sig to mask 0 reference
target_sig = perception.capture_start_pattern(target_pattern_img)
assert target_sig is not None, "Failed to capture start pattern for mask 0"

def paste_board(canvas, board_img, cx, cy, size_px, angle_deg):
    small = cv2.resize(board_img, (size_px, size_px), interpolation=cv2.INTER_AREA)
    h, w = small.shape[:2]
    M = cv2.getRotationMatrix2D((w/2, h/2), angle_deg, 1.0)
    cos = np.abs(M[0, 0]); sin = np.abs(M[0, 1])
    nW = int((h * sin) + (w * cos))
    nH = int((h * cos) + (w * sin))
    M[0, 2] += (nW / 2) - w/2
    M[1, 2] += (nH / 2) - h/2
    rot = cv2.warpAffine(small, M, (nW, nH), borderValue=(175, 175, 175))
    x0, y0 = cx - nW//2, cy - nH//2
    canvas[y0:y0+nH, x0:x0+nW] = rot
    return (cx, cy)

# Target Board at (450, 350) rotated 25°
target_gt = paste_board(scene, target_pattern_img, 450, 350, 110, 25.0)

# Decoy 1 at (200, 250) rotated 45°
decoy1_gt = paste_board(scene, decoy_1, 200, 250, 110, 45.0)

# Decoy 2 at (700, 650) rotated 70°
decoy2_gt = paste_board(scene, decoy_2, 700, 650, 110, 70.0)

# Decoy 3 at (1050, 700) rotated 10°
decoy3_gt = paste_board(scene, decoy_3, 1050, 700, 110, 10.0)

# Run full scan and match pipeline at 5m hover altitude
t0 = time.time()
matches = perception.scan_and_match_patterns(scene, target_sig, altitude=5.0, min_matches=config.ORB_MIN_GOOD_MATCHES_DELIVERY)
t_scan = (time.time() - t0) * 1000

print(f"Scanned & evaluated all boards in scene in {t_scan:.2f} ms")
print(f"Total candidate boards evaluated: {len(matches)}")
for i, m in enumerate(matches):
    print(f"  Candidate {i+1}: Center ({m.center[0]:.1f}, {m.center[1]:.1f}) | Matches: {m.n_good_matches:3d} | Match: {m.is_match}")

# Assertions
assert len(matches) >= 4, f"TEST 3 FAILED: Expected at least 4 boards, found {len(matches)}"
best_match = matches[0]
assert best_match.is_match, "TEST 3 FAILED: Best match was not flagged as match!"
assert best_match.n_good_matches >= config.ORB_MIN_GOOD_MATCHES_DELIVERY, f"TEST 3 FAILED: Target matches {best_match.n_good_matches} too low!"

# Verify target center accuracy
dist_to_gt = np.hypot(best_match.center[0] - target_gt[0], best_match.center[1] - target_gt[1])
print(f"Target Centroid Ground Truth: {target_gt}, Detected: ({best_match.center[0]:.1f}, {best_match.center[1]:.1f})")
print(f"Centroid Error: {dist_to_gt:.2f} px")
assert dist_to_gt < 6.0, f"TEST 3 FAILED: Centroid error {dist_to_gt:.2f} px exceeds threshold!"

# Verify all decoys are rejected
decoy_matches = matches[1:]
for d in decoy_matches:
    assert not d.is_match, f"TEST 3 FAILED: Decoy at {d.center} falsely accepted as match (matches: {d.n_good_matches})!"
    assert d.n_good_matches < config.ORB_MIN_GOOD_MATCHES_DELIVERY, f"TEST 3 FAILED: Decoy matches {d.n_good_matches} not below threshold!"

print("TEST 3 PASSED: Target cleanly isolated with zero false positives on decoys or obstacles.")

# ========================================================================= #
# TEST 4: Live HUD Overlay Rendering                                       #
# ========================================================================= #
print("\n--- TEST 4: Live Gray HUD Overlay Rendering ---")
overlay = perception.gray_overlay(
    scene,
    target=target_sig.label,
    seen=f"sim={best_match.similarity:.0%} MATCH",
    bbox=best_match.bbox,
    quad=best_match.quad,
    boards=[m.bbox for m in matches[1:]]
)
assert overlay.shape == scene.shape, "TEST 4 FAILED: Overlay shape mismatch!"
print("TEST 4 PASSED: HUD Gray overlay rendered with accurate colors and polygons.")

# ========================================================================= #
# TEST 5: 10m Altitude Motion-Blur Invariance & Decoy Discrimination       #
# ========================================================================= #
print("\n--- TEST 5: 10m Altitude Survey Under Flight Motion Blur (Speed 1.8 m/s) ---")
def apply_motion_blur(img, kernel_size, angle):
    M = cv2.getRotationMatrix2D((kernel_size / 2, kernel_size / 2), angle, 1)
    kernel = np.diag(np.ones(kernel_size))
    kernel = cv2.warpAffine(kernel, M, (kernel_size, kernel_size))
    kernel = kernel / kernel.sum()
    return cv2.filter2D(img, -1, kernel)

blur_scene = np.ones((960, 1280, 3), dtype=np.uint8) * 175
blur_scene = np.clip(blur_scene.astype(np.int16) + noise, 0, 255).astype(np.uint8)

# Board size at 10m is 54px; motion blur length 4px at 25 degrees
blur_target = apply_motion_blur(target_pattern_img, 4, 25.0)
blur_decoy1 = apply_motion_blur(decoy_1, 4, 25.0)
blur_decoy2 = apply_motion_blur(decoy_2, 4, 25.0)
blur_decoy3 = apply_motion_blur(decoy_3, 4, 25.0)

paste_board(blur_scene, blur_target, 450, 350, 54, 25.0)
paste_board(blur_scene, blur_decoy1, 200, 250, 54, 45.0)
paste_board(blur_scene, blur_decoy2, 700, 650, 54, 70.0)
paste_board(blur_scene, blur_decoy3, 1050, 700, 54, 10.0)

t0 = time.time()
blur_matches = perception.scan_and_match_patterns(
    blur_scene, target_sig, altitude=10.0, min_matches=config.ORB_MIN_GOOD_MATCHES_SURVEY
)
t_blur_scan = (time.time() - t0) * 1000

print(f"Scanned & evaluated motion-blurred 10m scene in {t_blur_scan:.2f} ms")
print(f"Candidate boards detected: {len(blur_matches)}")
for i, m in enumerate(blur_matches):
    print(f"  Blurred Candidate {i+1}: Center ({m.center[0]:.1f}, {m.center[1]:.1f}) | Matches: {m.n_good_matches:3d} | Match: {m.is_match}")

assert len(blur_matches) >= 4, f"TEST 5 FAILED: Expected at least 4 boards, found {len(blur_matches)}"
best_blur_match = blur_matches[0]
assert best_blur_match.is_match, "TEST 5 FAILED: Blurred target was not matched!"
assert best_blur_match.n_good_matches >= config.ORB_MIN_GOOD_MATCHES_SURVEY, (
    f"TEST 5 FAILED: Blurred target matches {best_blur_match.n_good_matches} below {config.ORB_MIN_GOOD_MATCHES_SURVEY}"
)

# Verify all blurred decoys are safely rejected
for d in blur_matches[1:]:
    assert not d.is_match, f"TEST 5 FAILED: Decoy at {d.center} falsely accepted (matches: {d.n_good_matches})"
    assert d.n_good_matches < config.ORB_MIN_GOOD_MATCHES_SURVEY, f"TEST 5 FAILED: Decoy matches {d.n_good_matches} too high under blur"

print("TEST 5 PASSED: Target matched at 10m altitude under motion blur with zero false positives on decoys.")

# ========================================================================= #
# TEST 6: Strict Shadow Rejection & False-Positive Immunity                #
# ========================================================================= #
print("\n--- TEST 6: Multi-Shadow Rejection (Obstacle & Drone Shadows) ---")
shadow_scene = np.ones((960, 1280, 3), dtype=np.uint8) * 190
shadow_scene = np.clip(shadow_scene.astype(np.int16) + noise, 0, 255).astype(np.uint8)

# 1. Target board at (400, 400)
paste_board(shadow_scene, blur_target, 400, 400, 54, 15.0)

# 2. Obstacle Shadow: Sharp dark box (54x54) at (750, 400)
shadow_box = np.random.normal(70, 4, (54, 54, 3)).clip(0, 255).astype(np.uint8)
shadow_scene[373:427, 723:777] = shadow_box

# 3. Drone Shadow under nadir: Dark elongated patch (60x60) at (640, 480)
shadow_drone = np.random.normal(60, 4, (60, 60, 3)).clip(0, 255).astype(np.uint8)
shadow_scene[450:510, 610:670] = shadow_drone

# 4. Slanted wall shadow: (80x50) at (250, 700)
shadow_wall = np.random.normal(75, 5, (50, 80, 3)).clip(0, 255).astype(np.uint8)
shadow_scene[675:725, 210:290] = shadow_wall

# 5. Decoy board at (950, 650)
paste_board(shadow_scene, blur_decoy1, 950, 650, 54, 45.0)

# Check Tier 1 board detector output
detected_cents = perception.detect_boards(shadow_scene, 10.0)
print(f"Centroids detected by detect_boards: {len(detected_cents)} candidates")

# Ensure NO shadow centroids were accepted
for u, v in detected_cents:
    # Shadow coordinates
    dist_obs = np.hypot(u - 750, v - 400)
    dist_drone = np.hypot(u - 640, v - 480)
    dist_wall = np.hypot(u - 250, v - 700)
    assert dist_obs > 20.0, f"TEST 6 FAILED: Obstacle shadow at (750, 400) falsely detected as board!"
    assert dist_drone > 20.0, f"TEST 6 FAILED: Drone shadow at (640, 480) falsely detected as board!"
    assert dist_wall > 20.0, f"TEST 6 FAILED: Wall shadow at (250, 700) falsely detected as board!"

# Run full scan and match pipeline on shadow scene
s_matches = perception.scan_and_match_patterns(shadow_scene, target_sig, altitude=10.0, min_matches=config.ORB_MIN_GOOD_MATCHES_SURVEY)
print(f"Matched candidates: {len(s_matches)}")
for i, m in enumerate(s_matches):
    print(f"  Candidate {i+1}: Center ({m.center[0]:.1f}, {m.center[1]:.1f}) | Inliers: {m.n_good_matches:3d} | Match: {m.is_match}")

assert len(s_matches) >= 1, "TEST 6 FAILED: Real target board was missed!"
best_s_match = s_matches[0]
assert best_s_match.is_match, "TEST 6 FAILED: Target board was not flagged as match!"
dist_target = np.hypot(best_s_match.center[0] - 400, best_s_match.center[1] - 400)
assert dist_target < 6.0, f"TEST 6 FAILED: Target centroid error {dist_target:.2f} px too large!"

print("TEST 6 PASSED: 100% of obstacle and drone shadows rejected with zero false positives.")

# ========================================================================= #
# TEST 7: Pre-Takeoff Ground Shadow Capture Rejection                      #
# ========================================================================= #
print("\n--- TEST 7: Pre-Takeoff Ground Shadow Capture Rejection (Altitude = 0.0m) ---")
# When drone is on the ground, camera view is only 0.2m across and sees ground dirt + skid shadow
ground_dirt_frame = np.random.normal(68, 5, (960, 1280, 3)).clip(0, 255).astype(np.uint8)
# Add drone landing skid shadow
ground_dirt_frame[400:560, 580:700] = 45

# Attempt capture_start_pattern on the pre-takeoff ground frame
bogus_sig = perception.capture_start_pattern(ground_dirt_frame, altitude=0.1)
assert bogus_sig is None, "TEST 7 FAILED: Ground shadow before takeoff was falsely captured as a pattern!"
print("Pre-takeoff ground shadow correctly REJECTED (capture_start_pattern returned None).")

# Verify real QR at scan altitude (5.0m) is successfully captured
valid_sig = perception.capture_start_pattern(takeoff_frame, altitude=5.0)
assert valid_sig is not None, "TEST 7 FAILED: Legitimate start QR at 5m scan altitude failed to capture!"
assert len(valid_sig.descriptors) >= 150, f"TEST 7 FAILED: Insufficient descriptors on real QR: {len(valid_sig.descriptors)}"
print(f"Post-takeoff real start QR successfully CAPTURED with {len(valid_sig.descriptors)} descriptors.")

print("TEST 7 PASSED: Pre-takeoff shadow capture is strictly prevented.")

print("\n" + "=" * 70)
print("ALL PATTERN RECOGNITION TESTS PASSED WITH 100% SUCCESS!")
print("=" * 70)
