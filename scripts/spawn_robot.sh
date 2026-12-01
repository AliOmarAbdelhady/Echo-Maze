#!/usr/bin/env bash
# ==============================================================================
# spawn_robot.sh - Spawn EchoMaze Robot in Running Gazebo Simulation
#
# Usage:
#   ./scripts/spawn_robot.sh [x] [y] [z] [yaw] [world_name]
# Example:
#   ./scripts/spawn_robot.sh 0.0 0.0 0.05 1.570796 echomaze_world
# ==============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [ "${ECHOMAZE_SKIP_ROS_SOURCE:-0}" != "1" ] && [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

X="${1:-0.0}"
Y="${2:-0.0}"
Z="${3:-0.05}"
YAW="${4:-0.0}"
WORLD="${5:-echomaze_world}"

MODEL_PATH="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/models/echomaze_robot/model.sdf"

if [ ! -f "${MODEL_PATH}" ]; then
    echo "[spawn_robot] ERROR: Model SDF file not found at '${MODEL_PATH}'." >&2
    exit 1
fi

if ! command -v ros2 &> /dev/null; then
    echo "[spawn_robot] ERROR: 'ros2' command not found in PATH. Ensure ROS 2 environment is sourced." >&2
    exit 1
fi

echo "[spawn_robot] Spawning echomaze_robot at (x=${X}, y=${Y}, z=${Z}, yaw=${YAW}) in world '${WORLD}'..."
if ! ros2 run ros_gz_sim create \
    -world "${WORLD}" \
    -file "${MODEL_PATH}" \
    -name "echomaze_robot" \
    -x "${X}" -y "${Y}" -z "${Z}" -Y "${YAW}"; then
    echo "[spawn_robot] ERROR: Failed to spawn echomaze_robot in world '${WORLD}' (exit status: $?)." >&2
    exit 1
fi

echo "[spawn_robot] Robot spawned successfully."
