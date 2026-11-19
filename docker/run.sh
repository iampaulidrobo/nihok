#!/usr/bin/env bash
# Runs a command in the Nihok ROS 2 Jazzy container (named "nihok"), starting it first if it isn't running:
#   ./run.sh                                          a shell, in /nihok_ws
#   ./run.sh colcon build --symlink-install           build the workspace
#   ./run.sh ros2 launch nihok_description n_rviz.launch.py   (or n_gazebo / n_combined; add model:=urdf)
#   ./run.sh stop                                     stop and remove the container
# The container keeps running in between, so VS Code can attach to it too.
# Windows (RViz, Gazebo) open on your screen; the first start builds the image (~5 GB, a few minutes).
set -e
cd "$(dirname "$(readlink -f "$0")")"
if [ "$1" = stop ]; then exec docker compose down; fi
xhost +si:localuser:"$(id -un)" >/dev/null 2>&1 || true   # let the container (same user id) draw on this display
if [ "$(docker inspect -f '{{.State.Running}}' nihok 2>/dev/null)" != true ]; then
  docker compose up -d --quiet-pull
fi
if [ $# -eq 0 ]; then set -- bash; fi
if [ -t 0 ] && [ -t 1 ]; then tty=(-it); else tty=(-i); fi
exec docker exec "${tty[@]}" -w /nihok_ws nihok /entrypoint.sh "$@"
