#!/usr/bin/env bash
#
# Point the camera/gimbal at a pitch angle (quick test, no ROS 2 needed).
# The gimbal is a pure position servo: it snaps to the angle and HOLDS until the next
# command. Moves with the drone body (no stabilization) — its only job is the camera view.
#
#   ./set_camera_angle.sh <radians>     e.g.  ./set_camera_angle.sh 0.6   (~34 deg down)
#                                              ./set_camera_angle.sh 0     (level/forward)
#   range ~ -1.57 .. 1.57
#
# Equivalent ROS 2 path (same result):
#   ros2 topic pub -1 /aerothon/gimbal_cmd std_msgs/msg/Float64 "{data: <radians>}"

set -u

ANGLE="${1:-}"
if [ -z "$ANGLE" ]; then
  echo "usage: $0 <radians>   (e.g. 0.6 ; range ~ -1.57..1.57)" >&2
  exit 1
fi

# Auto-detect the live servo topic (robust to the PX4 instance suffix _0).
SERVO_TOPIC="$(gz topic -l 2>/dev/null | grep -m1 -E '/model/.*/servo_0$')"
SERVO_TOPIC="${SERVO_TOPIC:-/model/aerothon_drone_0/servo_0}"

echo "[set_camera_angle] $SERVO_TOPIC <- ${ANGLE} rad"
gz topic -t "$SERVO_TOPIC" -m gz.msgs.Double -p "data: ${ANGLE}"
