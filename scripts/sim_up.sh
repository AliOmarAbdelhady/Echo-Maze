#!/usr/bin/env bash
# ==============================================================================
# sim_up.sh - One-Click Headless Gazebo Simulation Launcher for EchoMaze
#
# Starts Gazebo Harmonic headless server, ROS-GZ parameter bridge,
# and the sim_adapter bridge node.
#
# Headless by default (CI-safe). Opt-in GUI window on the laptop screen:
#     ECHOMAZE_SIM_GUI=1 scripts/sim_up.sh [world.sdf]
# On a host without Gazebo this starts the Docker container with the X display
# forwarded (docker-compose.gui.yml); inside the container / with a host gz it
# also runs the `gz sim -g` client next to the headless server.
# ==============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WORKSPACE_ROOT}"

if [ "${ECHOMAZE_TEST_DRY_RUN:-0}" = "1" ]; then
    echo "WORKSPACE_ROOT=${WORKSPACE_ROOT}"
    exit 0
fi

echo "============================================================"
echo "    EchoMaze Simulation Environment Startup (sim_up.sh)     "
echo "============================================================"

# --- Opt-in GUI: host side -> relaunch inside Docker with X forwarding --------
if [ "${ECHOMAZE_SIM_GUI:-0}" = "1" ] && ! command -v gz &> /dev/null && [ ! -f /.dockerenv ]; then
    SIM_DIR="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim"
    if [ -z "${DISPLAY:-}" ]; then
        echo "[sim_up] ECHOMAZE_SIM_GUI=1 but DISPLAY is not set (no graphical session)."
        echo "[sim_up] Run from a desktop terminal, or use headless mode (unset ECHOMAZE_SIM_GUI)."
        exit 1
    fi
    # Scope X access to this machine's local users only (never network hosts).
    # Prefer the user's own Xauthority cookie (mounted read-only); additionally
    # allow local root (the container user) and revert on exit.
    export ECHOMAZE_XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"
    [ -f "${ECHOMAZE_XAUTH}" ] || export ECHOMAZE_XAUTH=/dev/null
    XHOST_ADDED=0
    if command -v xhost &> /dev/null && xhost +SI:localuser:root &> /dev/null; then
        XHOST_ADDED=1
    fi
    trap '[ "${XHOST_ADDED}" = 1 ] && xhost -SI:localuser:root &> /dev/null || true' EXIT
    echo "[sim_up] GUI mode: forwarding DISPLAY=${DISPLAY} into Docker (xhost: local root only)."
    docker compose -f "${SIM_DIR}/docker-compose.yml" -f "${SIM_DIR}/docker-compose.gui.yml" \
        run --rm --no-deps echomaze_gazebo bash /workspace/scripts/sim_up.sh "$@"
    exit $?
fi

# Source ROS 2 if installed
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
    fi
fi

# Source local workspace if built
if [ "${ECHOMAZE_SKIP_ROS_SOURCE:-0}" != "1" ] && [ -f "${WORKSPACE_ROOT}/ros2_ws/install/setup.bash" ]; then
    source "${WORKSPACE_ROOT}/ros2_ws/install/setup.bash"
fi

DEFAULT_WORLD="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/worlds/maze_8x8.sdf"
WORLD_SDF="${1:-${DEFAULT_WORLD}}"
BRIDGE_CFG="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/config/bridge_config.yaml"

# 1. Generate maze world if missing
if [ ! -f "${WORLD_SDF}" ]; then
    echo "[sim_up] Generating default 8x8 maze world..."
    python3 "${WORKSPACE_ROOT}/tools/gen_maze_world.py" \
        --rows 8 --cols 8 --seed 42 --loops 0.15 \
        --out-sdf "${DEFAULT_WORLD}" \
        --out-json "${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/worlds/maze_8x8.json"
fi

# Set Gazebo resource path so it discovers echomaze_robot model
export GZ_SIM_RESOURCE_PATH="${WORKSPACE_ROOT}:${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/models:${GZ_SIM_RESOURCE_PATH:-}"

# Check if gz command is present on host
if ! command -v gz &> /dev/null; then
    echo "[sim_up] Gazebo ('gz') not found in PATH."
    echo "[sim_up] To run via Docker container:"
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
GUI_PID=""

cleanup() {
    echo ""
    echo "[sim_up] Shutting down simulation processes..."
    [ -n "${GUI_PID}" ] && kill -TERM "${GUI_PID}" 2>/dev/null || true
    [ -n "${ADAPTER_PID}" ] && kill -TERM "${ADAPTER_PID}" 2>/dev/null || true
    [ -n "${BRIDGE_PID}" ] && kill -TERM "${BRIDGE_PID}" 2>/dev/null || true
    [ -n "${GZ_PID}" ] && kill -TERM "${GZ_PID}" 2>/dev/null || true
    wait 2>/dev/null || true
    echo "[sim_up] Shutdown complete."
}
trap cleanup EXIT SIGINT SIGTERM

echo "[sim_up] 1. Launching Gazebo Harmonic headless server (gz sim -s -r)..."
echo "[sim_up] World file: ${WORLD_SDF}"
gz sim -s -r "${WORLD_SDF}" --headless-rendering &
GZ_PID=$!

if [ "${ECHOMAZE_SIM_GUI:-0}" = "1" ]; then
    # QT_QPA_PLATFORM=offscreen (headless default) would hide the window.
    [ "${QT_QPA_PLATFORM:-}" = "offscreen" ] && export QT_QPA_PLATFORM=xcb
    echo "[sim_up] GUI mode: starting gz sim -g client on DISPLAY=${DISPLAY:-unset}..."
    sleep 3
    gz sim -g &
    GUI_PID=$!
fi

echo "[sim_up] Waiting for Gazebo server to initialize..."
sleep "${GZ_STARTUP_WAIT:-4}"
check_alive "${GZ_PID}" "Gazebo server (gz sim)" || exit $?
if [ -n "${GUI_PID}" ]; then
    check_alive "${GUI_PID}" "Gazebo GUI client (gz sim -g)" || exit $?
fi

echo "[sim_up] 2. Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="${BRIDGE_CFG}" &
BRIDGE_PID=$!
sleep "${BRIDGE_STARTUP_WAIT:-3}"
check_alive "${BRIDGE_PID}" "ros_gz_bridge parameter_bridge" || exit $?

echo "[sim_up] 3. Starting echomaze_sim sim_adapter node..."
export PYTHONPATH="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim:${PYTHONPATH:-}"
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
[ -n "${GUI_PID}" ] && MONITORED_PIDS+=("${GUI_PID}")

EXIT_CODE=0
if wait -n "${MONITORED_PIDS[@]}"; then
    EXIT_CODE=0
else
    EXIT_CODE=$?
fi

echo "[sim_up] A monitored simulation process exited with status ${EXIT_CODE}."
exit "${EXIT_CODE}"
