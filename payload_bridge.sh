#!/usr/bin/env bash
#
# Aerothon payload bridge: exposes the drone's gimbal + camera + lidar on ROS 2 via
# ros_gz_bridge. The gimbal is a pure position servo decoupled from PX4 — it is driven
# ONLY over this bridge (or set_camera_angle.sh), never by the flight controller.
#
#   Command the camera angle (from this PC now, or the Pi 5 later — identical):
#     ros2 topic pub -1 /aerothon/gimbal_cmd std_msgs/msg/Float64 "{data: 0.6}"
#       data = pitch in radians, range ~ -1.57 .. 1.57. Holds until the next message.
#
#   Read the payload:
#     ros2 topic echo /arducam            # sensor_msgs/Image
#     ros2 topic echo /drone/rangefinder  # sensor_msgs/LaserScan
#
# Auto-started by run_arena.sh, or run standalone: ./payload_bridge.sh

set -u

# Source ROS 2 if not already in the environment.
# (ROS setup scripts are not `set -u` safe, so relax nounset around the source.)
if [ -z "${ROS_DISTRO:-}" ]; then
  set +u
  # shellcheck disable=SC1091
  [ -f /opt/ros/humble/setup.bash ] && . /opt/ros/humble/setup.bash
  set -u
fi

# Auto-detect the live servo topic so we don't hard-code the PX4 instance suffix
# (e.g. /model/aerothon_drone_0/servo_0). Falls back to the default name.
SERVO_TOPIC="$(gz topic -l 2>/dev/null | grep -m1 -E '/model/.*/servo_0$')"
SERVO_TOPIC="${SERVO_TOPIC:-/model/aerothon_drone_0/servo_0}"
echo "[payload_bridge] gimbal servo topic: $SERVO_TOPIC"

# Bridge specs:  <topic>@<ros_type><dir><gz_type>
#   ]  ROS -> gz  (we publish a Float64 angle, gz receives a Double setpoint)
#   [  gz  -> ROS (lidar flows into ROS 2)
#
# NOTE: /arducam is intentionally NOT bridged. The autonomy reads the camera
# straight off gz-transport, so bridging the 1280x960 image stream into ROS would
# be a pure CPU cost with no consumer. Re-add this line if you want the image in
# ROS for rviz/rosbag:  "/arducam@sensor_msgs/msg/Image[gz.msgs.Image" \
exec ros2 run ros_gz_bridge parameter_bridge \
  "${SERVO_TOPIC}@std_msgs/msg/Float64]gz.msgs.Double" \
  "/drone/rangefinder@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
  --ros-args -r "${SERVO_TOPIC}:=/aerothon/gimbal_cmd"
