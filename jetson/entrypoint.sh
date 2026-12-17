#!/bin/bash
# Source ROS and the workspace, then run the command (default: an interactive shell).
set -e
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
