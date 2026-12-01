#!/usr/bin/env bash
# EchoMaze Docker Test Runner
# NOTE: To be run inside the Docker container or via docker exec once Gazebo / replay lease is free.
# DO NOT RUN WHILE GAZEBO REPLAY IS RUNNING.
set -uo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR" || exit 1

FAILED=0
LOGS_DIR="$ROOT_DIR/logs/docker"
mkdir -p "$LOGS_DIR"

echo "=== Running EchoMaze ROS Docker Test Matrix ==="

# Source ROS 2 environment
if [ -f "/opt/ros/humble/setup.bash" ]; then
  source /opt/ros/humble/setup.bash
elif [ -f "/opt/ros/jazzy/setup.bash" ]; then
  source /opt/ros/jazzy/setup.bash
fi

# Source workspace install if available
if [ -f "$ROOT_DIR/ros2_ws/install/setup.bash" ]; then
  source "$ROOT_DIR/ros2_ws/install/setup.bash"
fi

export PYTHONPATH="$ROOT_DIR/ros2_ws/src/echomaze_brain:$ROOT_DIR/ros2_ws/src/echomaze_ui_bridge:${PYTHONPATH:-}"

echo "1. Running echomaze_brain ROS scenario tests..."
pytest "$ROOT_DIR/ros2_ws/src/echomaze_brain/test/test_scenario_brain_ros.py" -v | tee "$LOGS_DIR/brain-ros-scenarios.log"
if [ ${PIPESTATUS[0]} -ne 0 ]; then FAILED=1; fi

echo "2. Running echomaze_brain full ROS mode suite..."
pytest "$ROOT_DIR/ros2_ws/src/echomaze_brain/test/test_scan_ros.py" "$ROOT_DIR/ros2_ws/src/echomaze_brain/test/test_brain_node_modes.py" -v | tee "$LOGS_DIR/brain-ros-modes.log"
if [ ${PIPESTATUS[0]} -ne 0 ]; then FAILED=1; fi

echo "3. Running echomaze_ui_bridge ROS tests..."
pytest "$ROOT_DIR/ros2_ws/src/echomaze_ui_bridge/test/test_scenario_ui_bridge_ros.py" "$ROOT_DIR/ros2_ws/src/echomaze_ui_bridge/test/test_autonomy_api.py" -v | tee "$LOGS_DIR/ui-bridge-ros.log"
if [ ${PIPESTATUS[0]} -ne 0 ]; then FAILED=1; fi

if [ $FAILED -eq 0 ]; then
  echo "All ROS Docker suites PASSED."
  exit 0
else
  echo "Some ROS Docker suites FAILED."
  exit 1
fi
