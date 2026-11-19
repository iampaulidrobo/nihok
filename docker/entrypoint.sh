#!/usr/bin/env bash
# Sources ROS 2 Jazzy and, once it's built, the Nihok workspace, then runs the command.
set -e
source /opt/ros/jazzy/setup.bash
if [ -f /nihok_ws/install/setup.bash ]; then source /nihok_ws/install/setup.bash; fi
exec "$@"
