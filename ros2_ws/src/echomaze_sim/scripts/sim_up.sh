#!/usr/bin/env bash
# ==============================================================================
# sim_up.sh - One-Click Headless Gazebo Simulation Launcher for EchoMaze
#
# Starts Gazebo Harmonic headless server, ROS-GZ parameter bridge,
# and the sim_adapter bridge node.
# ==============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "${SCRIPT_DIR}/../../../../ros2_ws" ]; then
    WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
elif [ -d "${SCRIPT_DIR}/../worlds" ]; then
    WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
else
    WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
fi
cd "${WORKSPACE_ROOT}"

if [ "${ECHOMAZE_TEST_DRY_RUN:-0}" = "1" ]; then
    echo "WORKSPACE_ROOT=${WORKSPACE_ROOT}"
    exit 0
fi

echo "============================================================"
echo "    EchoMaze Simulation Environment Startup (sim_up.sh)     "
echo "============================================================"

# Source ROS 2 if installed on host
if [ "${ECHOMAZE_SKIP_ROS_SOURCE:-0}" != "1" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        echo "[sim_up] Sourcing /opt/ros/jazzy/setup.bash..."
        source /opt/ros/jazzy/setup.bash
    elif [ -f "/opt/ros/rolling/setup.bash" ]; then
        echo "[sim_up] Sourcing /opt/ros/rolling/setup.bash..."
        source /opt/ros/rolling/setup.bash
    elif [ -f "/opt/ros/iron/setup.bash" ]; then
        echo "[sim_up] Sourcing /opt/ros/iron/setup.bash..."
        source /opt/ros/iron/setup.bash
    else
        echo "[sim_up] Note: ROS 2 system install not detected on host."
        echo "[sim_up] If running inside Docker container, ROS 2 Jazzy is active."
    fi
fi

# Source local workspace if built
if [ "${ECHOMAZE_SKIP_ROS_SOURCE:-0}" != "1" ] && [ -f "${WORKSPACE_ROOT}/ros2_ws/install/setup.bash" ]; then
    source "${WORKSPACE_ROOT}/ros2_ws/install/setup.bash"
elif [ -f "${WORKSPACE_ROOT}/install/setup.bash" ]; then
    source "${WORKSPACE_ROOT}/install/setup.bash"
fi

# Resolve world and bridge config paths
if [ -d "${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim" ]; then
    SIM_PKG_DIR="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim"
else
    SIM_PKG_DIR="${WORKSPACE_ROOT}"
fi

DEFAULT_WORLD="${SIM_PKG_DIR}/worlds/maze_8x8.sdf"
WORLD_SDF="${1:-${DEFAULT_WORLD}}"
BRIDGE_CFG="${SIM_PKG_DIR}/config/bridge_config.yaml"

# 1. Generate maze world if missing
if [ ! -f "${WORLD_SDF}" ] && [ -f "${WORKSPACE_ROOT}/tools/gen_maze_world.py" ]; then
    echo "[sim_up] Generating default 8x8 maze world..."
    python3 "${WORKSPACE_ROOT}/tools/gen_maze_world.py" \
        --rows 8 --cols 8 --seed 42 --loops 0.15 \
        --out-sdf "${DEFAULT_WORLD}" \
        --out-json "${SIM_PKG_DIR}/worlds/maze_8x8.json"
fi

# Set Gazebo resource path so it discovers echomaze_robot model
export GZ_SIM_RESOURCE_PATH="${WORKSPACE_ROOT}:${SIM_PKG_DIR}/models:${GZ_SIM_RESOURCE_PATH:-}"

# Check if gz command is present on host
if ! command -v gz &> /dev/null; then
    echo "[sim_up] Gazebo ('gz') not found in PATH."
    echo "[sim_up] To run via Docker container when Docker is installed:"
    echo "       docker compose -f ros2_ws/src/echomaze_sim/docker-compose.yml up --build"
    echo "[sim_up] Standalone native simulator tests can be run via pytest."
    exit 0
fi

# Helper to verify child process health
check_alive() {
    local pid="$1"
    local name="$2"
    if ! kill -0 "${pid}" 2>/dev/null; then
        local rc=1
        wait "${pid}" 2>/dev/null || rc=$?
        echo "[sim_up] ERROR: ${name} (PID ${pid}) failed during startup or exited prematurely (exit code: ${rc})." >&2
        return "${rc}"
    fi
    return 0
}

GZ_PID=""
BRIDGE_PID=""
ADAPTER_PID=""

cleanup() {
    echo ""
    echo "[sim_up] Shutting down simulation processes..."
    [ -n "${ADAPTER_PID}" ] && kill -TERM "${ADAPTER_PID}" 2>/dev/null || true
    [ -n "${BRIDGE_PID}" ] && kill -TERM "${BRIDGE_PID}" 2>/dev/null || true
    [ -n "${GZ_PID}" ] && kill -TERM "${GZ_PID}" 2>/dev/null || true
    wait 2>/dev/null || true
    echo "[sim_up] Shutdown complete."
}
trap cleanup EXIT SIGINT SIGTERM

echo "[sim_up] 1. Launching Gazebo Harmonic headless server (gz sim -s -r)..."
gz sim -s -r "${WORLD_SDF}" --headless-rendering &
GZ_PID=$!

echo "[sim_up] Waiting for Gazebo server to initialize..."
sleep "${GZ_STARTUP_WAIT:-4}"
check_alive "${GZ_PID}" "Gazebo server (gz sim)" || exit $?

echo "[sim_up] 2. Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="${BRIDGE_CFG}" &
BRIDGE_PID=$!
sleep "${BRIDGE_STARTUP_WAIT:-3}"
check_alive "${BRIDGE_PID}" "ros_gz_bridge parameter_bridge" || exit $?

echo "[sim_up] 3. Starting echomaze_sim sim_adapter node..."
export PYTHONPATH="${SIM_PKG_DIR}:${PYTHONPATH:-}"
ADAPTER_ARGS=""
if [ -n "${ECHOMAZE_SONAR_MODEL:-}" ]; then
    ADAPTER_ARGS="--ros-args -p sonar_model:=${ECHOMAZE_SONAR_MODEL}"
fi
python3 -m echomaze_sim.sim_adapter ${ADAPTER_ARGS} &
ADAPTER_PID=$!
sleep "${ADAPTER_STARTUP_WAIT:-1}"
check_alive "${ADAPTER_PID}" "echomaze_sim sim_adapter node" || exit $?

echo "============================================================"
echo "    EchoMaze Simulation Active (Press Ctrl+C to terminate)  "
echo "    - Virtual ESP32 HAL Socket: UDP 127.0.0.1:6000          "
echo "    - Gazebo Bridge: Active                                 "
echo "============================================================"

# Supervise background processes; unblock if any process terminates
MONITORED_PIDS=("${GZ_PID}" "${BRIDGE_PID}" "${ADAPTER_PID}")

EXIT_CODE=0
if wait -n "${MONITORED_PIDS[@]}"; then
    EXIT_CODE=0
else
    EXIT_CODE=$?
fi

echo "[sim_up] A monitored simulation process exited with status ${EXIT_CODE}."
exit "${EXIT_CODE}"
