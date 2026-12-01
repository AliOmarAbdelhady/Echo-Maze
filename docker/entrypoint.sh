#!/usr/bin/env bash
# EchoMaze dev container entrypoint: make sure the ROS env hook exists, then run CMD.
set -e
if [[ -d /workspace && ! -f /workspace/environments/setup_ros2.sh && -f /workspace/docker/setup_ros2.sh ]]; then
  mkdir -p /workspace/environments
  cp /workspace/docker/setup_ros2.sh /workspace/environments/setup_ros2.sh
fi
exec "$@"
