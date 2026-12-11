#!/usr/bin/env python3
"""Download a YOLOv8n QR-code detection model for the Aerothon mission.

This is OPTIONAL — the pipeline works without it (falls back to
cv2.QRCodeDetectorAruco + pyzbar). Run once to enable YOLO-based localization:

    python3 worldofgz/aerothon_mission/models/download_qr_model.py

Requires: torch (pip install torch --index-url https://download.pytorch.org/whl/cpu)
          ultralytics (pip install ultralytics)
          huggingface_hub (pip install huggingface_hub)
"""
import os
import sys

DEST = os.path.join(os.path.dirname(__file__), "qr_yolov8n.pt")

if os.path.exists(DEST):
    print(f"Model already present: {DEST}")
    sys.exit(0)

os.makedirs(os.path.dirname(DEST), exist_ok=True)

# --- Option 1: download from Hugging Face (preferred) -----------------------
try:
    from huggingface_hub import hf_hub_download  # type: ignore
    print("Downloading QR YOLOv8 from Hugging Face (Piero2411/YOLOV8s-Barcode-Detection)...")
    # This model detects QR codes and barcodes — works well as a QR locator
    path = hf_hub_download(
        repo_id="Piero2411/YOLOV8s-Barcode-Detection",
        filename="YOLOV8s_Barcode_Detection.pt",
        local_dir=os.path.dirname(DEST),
        local_dir_use_symlinks=False,
    )
    import shutil
    shutil.copy(path, DEST)
    print(f"Saved to: {DEST}")
    sys.exit(0)
except Exception as e:
    print(f"HuggingFace download failed: {e}")
    print()
    print("=" * 60)
    print("Manual steps to enable YOLO QR locator:")
    print("  1. pip install huggingface_hub")
    print("  2. Run this script again")
    print()
    print("Or manually download from:")
    print("  https://huggingface.co/Piero2411/YOLOV8s-Barcode-Detection")
    print(f"  Save as: {DEST}")
    print()
    print("NOTE: The mission runs perfectly WITHOUT this model.")
    print("      cv2.QRCodeDetectorAruco is active and handles motion blur.")
    sys.exit(1)
