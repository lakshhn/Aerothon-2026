import json
import logging
import threading
import time
import zmq
import cv2
import numpy as np

from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

import sys
import os
_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
_MODELS_ROOT = os.path.abspath(os.path.join(_PKG_ROOT, '..'))
_REPO_ROOT = os.path.abspath(os.path.join(_MODELS_ROOT, '../..'))
for p in (_PKG_ROOT, _MODELS_ROOT, _REPO_ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    from aerothon_mission import config
except ImportError:
    try:
        from worldofgz.models.aerothon_mission import config
    except ImportError:
        import config

log = logging.getLogger("vision_node")
logging.basicConfig(level=logging.INFO)

# gz.msgs.PixelFormatType values
_PF_BGR_INT8 = 8

class VisionNode:
    def __init__(self):
        self.context = zmq.Context()
        self.pub = self.context.socket(zmq.PUB)
        self.pub.setsockopt(zmq.CONFLATE, 1)
        self.pub.bind("tcp://0.0.0.0:5556")
        log.info("Vision Node ZMQ PUB bound to tcp://0.0.0.0:5556")
        
        self.gz_node = Node()
        self.latest_frame = None
        self.lock = threading.Lock()
        
    def start(self):
        self.gz_node.subscribe(Image, config.GZ_CAMERA_TOPIC, self._on_image)
        log.info(f"Subscribed to Gazebo topic {config.GZ_CAMERA_TOPIC}")
        
        # Start processing thread (10Hz)
        self.thread = threading.Thread(target=self._process_loop, daemon=True)
        self.thread.start()
        
    def _on_image(self, msg: Image):
        try:
            h, w = msg.height, msg.width
            if h == 0 or w == 0:
                return
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            stride = msg.step if msg.step else w * 3
            if buf.size < h * stride:
                return
            px = buf[:h * stride].reshape(h, stride)[:, :w * 3].reshape(h, w, 3)
            if msg.pixel_format_type != _PF_BGR_INT8:
                px = px[:, :, ::-1]
            
            with self.lock:
                self.latest_frame = px.copy()
        except Exception as exc:
            pass

    def _process_loop(self):
        while True:
            frame = None
            with self.lock:
                if self.latest_frame is not None:
                    frame = self.latest_frame.copy()
                    self.latest_frame = None # clear to avoid re-processing
            
            if frame is not None:
                # Basic edge detection for wall avoidance
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                edges = cv2.Canny(gray, 50, 150)
                edge_count = cv2.countNonZero(edges)
                
                data = {
                    "timestamp": time.time(),
                    "edges_detected": edge_count
                }
                self.pub.send_string(json.dumps(data))
                
            time.sleep(0.1) # 10Hz

def main():
    node = VisionNode()
    node.start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        log.info("Vision node shutting down")

if __name__ == "__main__":
    main()
