import json
import logging
import time
import zmq

from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node

# Import config assuming this script is run as `python -m aerothon_mission.nodes.lidar_node`
# Actually, the user will probably run `python3 nodes/lidar_node.py` directly, so let's try to 
# make imports robust or just use sys.path.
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

log = logging.getLogger("lidar_node")
logging.basicConfig(level=logging.INFO)

def main():
    context = zmq.Context()
    pub = context.socket(zmq.PUB)
    pub.setsockopt(zmq.CONFLATE, 1)
    pub.bind("tcp://0.0.0.0:5555")
    log.info("LiDAR Node ZMQ PUB bound to tcp://0.0.0.0:5555")

    gz_node = Node()
    
    def _on_scan(msg: LaserScan):
        min_range = float("inf")
        for r in msg.ranges:
            if msg.range_min <= r <= msg.range_max:
                if r < min_range:
                    min_range = float(r)
        
        data = {
            "timestamp": time.time(),
            "distance": min_range
        }
        pub.send_string(json.dumps(data))
    
    gz_node.subscribe(LaserScan, config.GZ_RANGEFINDER_TOPIC, _on_scan)
    log.info(f"Subscribed to Gazebo topic {config.GZ_RANGEFINDER_TOPIC}")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        log.info("LiDAR node shutting down")

if __name__ == "__main__":
    main()
