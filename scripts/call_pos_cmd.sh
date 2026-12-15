#!/bin/bash

# Publish a one-shot position command, the ROS2 equivalent of
#   rostopic pub /planning/pos_cmd quadrotor_msgs/PositionCommand ...
#
# NOTE: the ROS1 version used the custom `quadrotor_msgs/PositionCommand`
# message of MARSIM. That simulator is ROS1-only and is not part of the ROS2
# port, so this helper publishes a standard geometry_msgs/PoseStamped on the
# same topic instead. Adapt the message type if your controller needs another
# type, e.g. after porting MARSIM's messages to ROS2.
#
# Usage: ./call_pos_cmd.sh <x> <y> <z>

if [ "$#" -ne 3 ]; then
  echo "Usage: $0 <x> <y> <z>"
  exit 1
fi

X_POS=$1
Y_POS=$2
Z_POS=$3

ros2 topic pub --once /planning/pos_cmd geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, pose: {position: {x: ${X_POS}, y: ${Y_POS}, z: ${Z_POS}}, orientation: {w: 1.0}}}"
