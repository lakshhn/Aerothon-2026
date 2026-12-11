# models/ directory — YOLO QR model weights

This directory holds the optional YOLO QR-code detection model used by
`lib/perception.py` for accurate bounding-box localization before decoding.

## How to enable YOLO-based QR localization

```bash
# 1. Install torch (CPU-only build, ~200 MB)
pip install torch --index-url https://download.pytorch.org/whl/cpu

# 2. Download the QR model
python3 worldofgz/aerothon_mission/models/download_qr_model.py
```

The mission runs perfectly **without** this — `cv2.QRCodeDetectorAruco`
(ArUco-based finder-pattern detection) is always active and handles motion blur.
YOLO adds a third localization pass for even tighter bounding boxes.

## Expected file

```
models/
  qr_yolov8n.pt    ← YOLOv8n fine-tuned on QR/barcode dataset
  qr_yolov8n.onnx  ← ONNX alternative (no torch needed, OpenCV DNN)
```

## Pipeline flow (in `perception.decode_qrs`)

```
Frame
  ├─ YOLO locator        → bboxes  ─┐
  ├─ ArUco locator       → bboxes  ─┼─ ROI crop + upscale (3×)
  └─ Standard cv2 detect → bboxes  ─┘   └─ 5 preprocessing variants
                                              └─ pyzbar / cv2 decode
+ full-frame decode (safety net)
```
