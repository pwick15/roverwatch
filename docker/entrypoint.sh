#!/bin/bash
# Load ROS 2 and our workspace, then run whatever command `docker run` was given.
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"
