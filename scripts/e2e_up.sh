#!/usr/bin/env bash
# Bring up EchoMaze's Gazebo + ESP32 native_sim + ROS stack.
# Headless by default (CI-safe). Pass --gui to open Gazebo 3D desktop window.
set -Eeuo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$ROOT/logs"
PID_DIR="$LOG_DIR/e2e-pids"
CONTAINER="echomaze-e2e-gazebo"
IMAGE="${ECHOMAZE_SIM_IMAGE:-echomaze-sim:jazzy}"
SIZE=8
SEED=42
LOOPS=0
START_WEB=0
EXIT=""
START_CELL=""
START_HEADING=""
NO_SEAL_START=0
GUI=0
LAN=0

usage() { echo "Usage: $0 [--size N|ROWSxCOLS] [--seed N] [--loops 0..1] [--exit ROW,COL,SIDE] [--start-cell R,C] [--start-heading N|E|S|W] [--no-seal-start] [--web] [--gui] [--lan]"; }
while (($#)); do
  case "$1" in
    --size) SIZE="${2:?--size needs N (square) or ROWSxCOLS, each 3..16}"; shift 2 ;;
    --seed) SEED="${2:?--seed needs an integer}"; shift 2 ;;
    --loops) LOOPS="${2:?--loops needs a fraction}"; shift 2 ;;
    --exit) EXIT="${2:?--exit needs ROW,COL,SIDE (e.g. 3,3,N)}"; shift 2 ;;
    --start-cell) START_CELL="${2:?--start-cell needs ROW,COL (e.g. 1,1)}"; shift 2 ;;
    --start-heading) START_HEADING="${2:?--start-heading needs N|E|S|W}"; shift 2 ;;
    --no-seal-start) NO_SEAL_START=1; shift ;;
    --web) START_WEB=1; shift ;;
    --gui) GUI=1; shift ;;
    --lan) LAN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
# Any maze the owner builds: --size accepts N (square, e.g. 4 or 8) or ROWSxCOLS
# (e.g. 5x7), each dimension 3..16. gen_maze_world.py has always been generic;
# the 4|8 gate was a stack-script-only limit (removed 2026-11-18, user request
# "works in ANY maze"). Non-square needs ROWSxCOLS because maze files keyed by
# tag must stay unique.
ROWS="$SIZE"; COLS="$SIZE"
if [[ "$SIZE" == *x* || "$SIZE" == *X* ]]; then
  ROWS="${SIZE%%[xX]*}"; COLS="${SIZE##*[xX]}"
fi
size_ok() { python3 -I -c 'import sys; r,c=int(sys.argv[1]),int(sys.argv[2]); sys.exit(0 if 3<=r<=16 and 3<=c<=16 else 1)' "$1" "$2"; }
[[ "$ROWS" =~ ^[0-9]+$ && "$COLS" =~ ^[0-9]+$ ]] && size_ok "$ROWS" "$COLS" \
  || { echo "size must be N or ROWSxCOLS with each side 3..16 (got: $SIZE)" >&2; exit 2; }
[[ "$SEED" =~ ^[0-9]+$ ]] || { echo "seed must be a non-negative integer" >&2; exit 2; }
python3 -I -c 'import sys; v=float(sys.argv[1]); sys.exit(0 if 0 <= v <= 1 else 1)' "$LOOPS" || { echo "loops must be in [0,1]" >&2; exit 2; }

[[ -z "$EXIT" || "$EXIT" =~ ^[0-9]+,[0-9]+,[NESWnesw]$ ]] || { echo "--exit must look like ROW,COL,SIDE" >&2; exit 2; }
[[ -z "$START_CELL" || "$START_CELL" =~ ^[0-9]+,[0-9]+$ ]] || { echo "--start-cell must look like ROW,COL" >&2; exit 2; }
[[ -z "$START_HEADING" || "$START_HEADING" =~ ^[NESWnesw]$ ]] || { echo "--start-heading must be N, E, S or W" >&2; exit 2; }
mkdir -p "$LOG_DIR" "$PID_DIR" "$LOG_DIR/prev"
shopt -s nullglob
for log_file in "$LOG_DIR"/*.log; do
  mv -f "$log_file" "$LOG_DIR/prev/"
done
shopt -u nullglob
if [[ -e "$PID_DIR/owner" ]]; then
  echo "An E2E stack already owns $PID_DIR; run scripts/e2e_down.sh first." >&2
  exit 1
fi
printf '%s
' "$$" > "$PID_DIR/owner"
export ECHOMAZE_E2E_ROOT="$ROOT" ECHOMAZE_E2E_PID_DIR="$PID_DIR" ECHOMAZE_E2E_CONTAINER="$CONTAINER"
cleanup_on_error() { "$ROOT/scripts/e2e_down.sh" >/dev/null 2>&1 || true; }
trap cleanup_on_error ERR
trap 'cleanup_on_error; exit 130' INT TERM

MAZE_DIR="$LOG_DIR/maze"
mkdir -p "$MAZE_DIR"
MAZE_TAG="${ROWS}x${COLS}-seed-${SEED}"
if [[ "$(python3 -I -c 'print(1 if float("'"$LOOPS"'")>0 else 0)')" == "1" ]]; then
  MAZE_TAG="${MAZE_TAG}-loops${LOOPS}"   # different loops = different maze: never share a tag
fi
GEN_EXIT=(--no-exit)   # sealed by default; escape mazes must pass --exit explicitly
if [[ -n "$EXIT" ]]; then
  MAZE_TAG="${MAZE_TAG}-exit-${EXIT//,/-}"
  GEN_EXIT=(--exit "$EXIT")
fi
# Any-maze options (2026-11-18): faithful topology + arbitrary start cell and
# facing. Each non-default option lands in the tag so maze files never collide.
GEN_START=()
if [[ -n "$START_CELL" ]]; then
  MAZE_TAG="${MAZE_TAG}-sc${START_CELL//,/-}"
  GEN_START+=(--start-cell "$START_CELL")
fi
if [[ -n "$START_HEADING" ]]; then
  MAZE_TAG="${MAZE_TAG}-h${START_HEADING^^}"
  GEN_START+=(--start-heading "${START_HEADING^^}")
fi
if ((NO_SEAL_START)); then
  MAZE_TAG="${MAZE_TAG}-faithful"
  GEN_START+=(--no-seal-start)
fi
MAZE_JSON="$MAZE_DIR/maze-${MAZE_TAG}.json"
MAZE_SDF="$MAZE_DIR/maze-${MAZE_TAG}.sdf"
MAZE_SDF_CONTAINER="/workspace/${MAZE_SDF#"$ROOT"/}"
python3 -I "$ROOT/tools/gen_maze_world.py" --rows "$ROWS" --cols "$COLS" --seed "$SEED"   --loops "$LOOPS" "${GEN_EXIT[@]}" "${GEN_START[@]}" --out-sdf "$MAZE_SDF" --out-json "$MAZE_JSON"
if [[ -n "${ECHOMAZE_GZ_RTF:-}" ]]; then
  sed -i "s|<real_time_factor>1.0</real_time_factor>|<real_time_factor>${ECHOMAZE_GZ_RTF}</real_time_factor>|g" "$MAZE_SDF"
fi
export ECHOMAZE_MAZE_JSON="$MAZE_JSON" ROS_DOMAIN_ID="${ECHOMAZE_E2E_DOMAIN:-42}"   # dedicated domain; ignore inherited ROS_DOMAIN_ID (apps worker uses 97)

python3 -I - "$START_WEB" <<'PY'
import socket, sys
ports = [("TCP", socket.SOCK_STREAM, 5000), ("TCP", socket.SOCK_STREAM, 8080),
         ("UDP", socket.SOCK_DGRAM, 6000), ("UDP", socket.SOCK_DGRAM, 6001)]
if sys.argv[1] == "1":
    ports.append(("TCP", socket.SOCK_STREAM, 5173))
for label, kind, port in ports:
    probe = socket.socket(socket.AF_INET, kind)
    if kind == socket.SOCK_STREAM:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # TIME_WAIT leftovers are not a conflict
    try:
        probe.bind(("127.0.0.1", port))
    except OSError as exc:
        raise SystemExit(f"required E2E {label} port {port} is already in use: {exc}")
    finally:
        probe.close()
PY
GZ_PARTITION="echomaze-e2e-$$"

# --- In-container mode (macOS: scripts/mac/echomaze up) ------------------------------
# When this script itself runs inside the echomaze-dev container (ECHOMAZE_IN_CONTAINER=1,
# Gazebo + ROS installed locally), the "Gazebo container" is this very container: the
# docker calls below become local commands. `docker run -d` only applies its -e variables;
# `docker exec -d` starts the command in its own session and records its PID so
# scripts/e2e_down.sh stops it like every other stack process. Linux hosts are unaffected.
if [[ "${ECHOMAZE_IN_CONTAINER:-0}" == 1 && -f /opt/ros/jazzy/setup.bash ]]; then
  echo "[e2e] In-container mode: Gazebo runs in this container (no Docker-in-Docker)"
  docker() {
    local sub="$1"; shift
    case "$sub" in
      image) return 0 ;;
      run)
        while (($#)); do
          case "$1" in
            -e) export "${2?}"; shift 2 ;;   # "$2" is a NAME=VALUE pair, exported verbatim
            *) shift ;;
          esac
        done
        return 0 ;;
      exec)
        local detach=0 envs=()
        while (($#)) && [[ "$1" == -* ]]; do
          case "$1" in
            -d) detach=1; shift ;;
            -e) envs+=("$2"); shift 2 ;;
            *) shift ;;
          esac
        done
        shift   # container name
        if ((detach)); then
          setsid env "${envs[@]}" "$@" </dev/null >/dev/null 2>&1 &
          printf '%s\n' "$!" > "$PID_DIR/container-$!.pid"
        else
          env "${envs[@]}" "$@"
        fi ;;
      *) echo "[e2e] docker $sub is not available in-container" >&2; return 1 ;;
    esac
  }
fi

DOCKER_DRI_OPTS=()
if [[ -d /dev/dri ]]; then
  DOCKER_DRI_OPTS+=(--device=/dev/dri:/dev/dri)
  for render_node in /dev/dri/renderD*; do
    [[ -c "$render_node" ]] || continue
    DOCKER_DRI_OPTS+=(--group-add "$(stat -c %g "$render_node")")
    break
  done
fi

DOCKER_GUI_OPTS=()
if ((GUI)); then
  if [[ -z "${DISPLAY:-}" ]]; then
    echo "[e2e] --gui requested but DISPLAY is not set (no graphical session)." >&2
    echo "[e2e] Run from a desktop terminal, or run headless without --gui." >&2
    exit 1
  fi
  export ECHOMAZE_XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"
  [[ -f "$ECHOMAZE_XAUTH" ]] || export ECHOMAZE_XAUTH=/dev/null
  if command -v xhost &>/dev/null; then
    xhost +SI:localuser:root &>/dev/null || true
  fi
  DOCKER_GUI_OPTS=(
    -e DISPLAY="$DISPLAY"
    -e XAUTHORITY=/tmp/.host.xauth
    -e QT_X11_NO_MITSHM=1
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    -v "${ECHOMAZE_XAUTH}:/tmp/.host.xauth:ro"
  )
fi

docker image inspect "$IMAGE" >/dev/null
docker run -d --name "$CONTAINER" --network host --ipc host --cap-add=SYS_NICE   -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -e QT_QPA_PLATFORM=offscreen   -e GZ_PARTITION="$GZ_PARTITION"   -e GZ_SIM_RESOURCE_PATH="/workspace:/workspace/ros2_ws/src/echomaze_sim/models"   "${DOCKER_DRI_OPTS[@]}" "${DOCKER_GUI_OPTS[@]}" -v "$ROOT:/workspace:rw" -w /workspace   "$IMAGE" bash -lc 'source /opt/ros/jazzy/setup.bash; exec sleep infinity' > "$LOG_DIR/gazebo-container.log" 2>&1

docker_exec() { docker exec "$CONTAINER" bash -lc "source /opt/ros/jazzy/setup.bash; $*"; }
wait_for() {
  local component="$1" timeout="$2"; shift 2
  local deadline=$((SECONDS + timeout))
  while ((SECONDS < deadline)); do
    if "$@" >/dev/null 2>&1; then echo "[e2e] healthy: $component"; return 0; fi
    sleep 1
  done
  echo "[e2e] health check timed out: $component (see logs/$component.log)" >&2
  return 1
}

echo "[e2e] Starting Gazebo world $ROWS x $COLS seed=$SEED"
docker exec -d "$CONTAINER" bash -lc "source /opt/ros/jazzy/setup.bash; exec nice -n -10 gz sim -s -r '$MAZE_SDF_CONTAINER' --headless-rendering > /workspace/logs/gazebo.log 2>&1"   >"$LOG_DIR/gazebo-launch.log" 2>&1
wait_for gazebo 45 docker_exec "pgrep -f '[g]z sim -s -r'"
wait_for gazebo_world 20 docker_exec "gz service -l | grep -q '/world/echomaze_world/control'"

if ((GUI)); then
  gui_env=(env -u LIBGL_ALWAYS_SOFTWARE vblank_mode=0)
  render_probe="$LOG_DIR/gazebo-gui-renderer.log"
  if [[ "${LIBGL_ALWAYS_SOFTWARE:-}" == 1 || "${LIBGL_ALWAYS_SOFTWARE:-}" == true ]]; then
    gui_env+=(LIBGL_ALWAYS_SOFTWARE=1)
    echo "Software renderer requested for the GUI" > "$render_probe"
  else
    timeout 8 docker exec "$CONTAINER" env -u LIBGL_ALWAYS_SOFTWARE glxinfo -B > "$render_probe" 2>&1 || true
    renderer="$(sed -n 's/^OpenGL renderer string: //p' "$render_probe" | head -1)"
    if [[ -z "$renderer" || "${renderer,,}" =~ llvmpipe|softpipe|swrast|software ]]; then
      gui_env+=(LIBGL_ALWAYS_SOFTWARE=1)
      echo "[e2e] Gazebo GUI uses software rendering (see $render_probe)"
    else
      echo "[e2e] Gazebo GUI hardware renderer: $renderer"
    fi
  fi
  echo "[e2e] Starting Gazebo GUI client (gz sim -g) on DISPLAY=$DISPLAY"
  # The Mesa worker cap applies to software GUI rendering only. Keep the physics server's
  # own EGL driver selection independent from the GUI renderer and any GUI override.
  docker exec -d -e "LP_NUM_THREADS=${ECHOMAZE_GUI_RENDER_THREADS:-2}" "$CONTAINER"     bash -lc 'source /opt/ros/jazzy/setup.bash; export QT_QPA_PLATFORM=xcb; exec "$@" > /workspace/logs/gazebo-gui.log 2>&1'     _ "${gui_env[@]}" gz sim -g > "$LOG_DIR/gazebo-gui-launch.log" 2>&1
  wait_for gazebo_gui 15 docker_exec "pgrep -f '[g]z sim -g'"
fi

docker exec -d "$CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; exec ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/workspace/ros2_ws/src/echomaze_sim/config/bridge_config.yaml > /workspace/logs/ros_gz_bridge.log 2>&1'   >"$LOG_DIR/ros_gz_bridge-launch.log" 2>&1
wait_for ros_gz_bridge 30 docker_exec "pgrep -f '[r]os_gz_bridge.*parameter_bridge'"
wait_for ros_gz_bridge_node 25 docker_exec "ros2 node list | grep -q 'ros_gz_bridge'"

# Ground-truth pose relay (fixer #8, 2026-11-18): streams Gazebo's
# /world/<world>/dynamic_pose/info and republishes the named model pose as
# PoseStamped on /sim/ground_truth_pose - the ui_bridge's "Use simulator
# position" source (never /odom, which drifts under braking).
docker exec -d "$CONTAINER" bash -lc 'source /opt/ros/jazzy/setup.bash; export PYTHONPATH=/workspace/ros2_ws/src/echomaze_sim:${PYTHONPATH}; exec python3 -m echomaze_sim.sim_truth_relay > /workspace/logs/sim_truth_relay.log 2>&1' >"$LOG_DIR/sim_truth_relay-launch.log" 2>&1

set +u   # ROS/colcon setup scripts read unset variables
source "$ROOT/environments/setup_ros2.sh" >"$LOG_DIR/ros-env.log" 2>&1
set -u
export ROS_DOMAIN_ID
start_host() {
  local name="$1"; shift
  setsid bash -lc 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID; exec "$@"' _ "$@"     >"$LOG_DIR/$name.log" 2>&1 &
  local pid=$!
  printf '%s
' "$pid" > "$PID_DIR/$name.pid"
}

# The adapter must be alive before firmware starts transmitting sensor state.
export PYTHONPATH="$ROOT/ros2_ws/src/echomaze_sim:${PYTHONPATH:-}"
start_host sim_adapter python3 -m echomaze_sim.sim_adapter
wait_for sim_adapter 25 bash -lc "ss -lun | grep -q ':6001 '"
wait_for sim_adapter_node 25 bash -lc "ros2 node list | grep -q 'sim_adapter_node'"

if [[ ! -x "$ROOT/firmware_esp32/.pio/build/native_sim/program" ]]; then
  if command -v pio >/dev/null 2>&1; then
    PIO_CMD=(pio)
  elif [[ -x "$HOME/.platformio/penv/bin/pio" ]]; then
    PIO_CMD=("$HOME/.platformio/penv/bin/pio")
  elif command -v uv >/dev/null 2>&1; then
    # This is the build invocation recorded in the plant characterisation notes.
    PIO_CMD=(uv run --with platformio pio)
  else
    echo "PlatformIO CLI unavailable; install pio or uv to build native_sim." >&2
    exit 1
  fi
  (cd "$ROOT/firmware_esp32" && "${PIO_CMD[@]}" run -e native_sim) >"$LOG_DIR/firmware-build.log" 2>&1
  [[ -x "$ROOT/firmware_esp32/.pio/build/native_sim/program" ]] || {
    echo "PlatformIO completed without producing native_sim/program; see logs/firmware-build.log" >&2
    exit 1
  }
fi
# Optional diagnostic wrapper, e.g. ECHOMAZE_FIRMWARE_WRAP="strace -f -tt -o logs/fw.strace"
start_host firmware ${ECHOMAZE_FIRMWARE_WRAP:-} "$ROOT/firmware_esp32/.pio/build/native_sim/program" 5000 6000
wait_for firmware 20 bash -lc "ss -ltn | grep -q ':5000 '"

# native_sim runs its link watchdog on sim time (the sensor-datagram clock), which is slower than wall
# time and catches up in jumps: pace the heartbeat on the firmware's own clock here. The hardware command
# (README.md) passes nothing and keeps the default wall-time heartbeat.
start_host echomaze_bridge "$ROOT/ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node" --ros-args   -p host:="${ECHOMAZE_BRIDGE_HOST:-127.0.0.1}" -p port:="${ECHOMAZE_BRIDGE_PORT:-5000}"   -p heartbeat_clock:="${ECHOMAZE_BRIDGE_HEARTBEAT_CLOCK:-firmware}"
wait_for echomaze_bridge 35 bash -lc "ros2 node list | grep -q '/echomaze_bridge'"
wait_for bridge_tcp_link 20 grep -q 'CONNECTED' "$LOG_DIR/echomaze_bridge.log"
wait_for firmware_tcp_link 20 grep -q 'Client connected' "$LOG_DIR/firmware.log"
start_host echomaze_brain "$ROOT/ros2_ws/install/echomaze_brain/lib/echomaze_brain/brain_node" --ros-args -p maze_width:="$COLS" -p maze_height:="$ROWS"   -p maze_metadata:="$MAZE_JSON" -p start_heading:=0 -p auto_resume:=true   # spawn yaw pi/2 = facing north (0N)
wait_for echomaze_brain 30 bash -lc "ros2 node list | grep -q 'echomaze_brain'"
start_host ui_bridge "$ROOT/ros2_ws/install/echomaze_ui_bridge/lib/echomaze_ui_bridge/ui_bridge_node"
wait_for ui_bridge 30 curl -fsS http://127.0.0.1:8080/api/status

if ((START_WEB)); then
  WEB_HOST="127.0.0.1"
  if ((LAN)); then
    WEB_HOST="0.0.0.0"
  fi
  start_host web pnpm --dir "$ROOT/apps/web" dev --host "$WEB_HOST" --port 5173
  wait_for web 30 curl -fsS http://127.0.0.1:5173/
fi

trap - ERR INT TERM
echo "[e2e] Stack ready. Ground truth: $MAZE_JSON"
echo "[e2e] Logs: $LOG_DIR/*.log; stop with scripts/e2e_down.sh"
echo "============================================================"
echo "    EchoMaze Interactive Stack Active"
if ((START_WEB)); then
  echo "    - Web App: http://127.0.0.1:5173/"
  if ((LAN)); then
    LAN_IP="$(ip -4 addr show scope global 2>/dev/null | awk '/inet / {print $2}' | cut -d/ -f1 | head -n1)"
    echo "    - LAN Access: http://${LAN_IP:-127.0.0.1}:5173/ (Mobile Gateway: ${LAN_IP:-127.0.0.1}:8080)"
  fi
fi
if ((GUI)); then
  echo "    - Gazebo GUI: Active 3D window on DISPLAY $DISPLAY"
else
  echo "    - Gazebo GUI: Headless server (pass --gui to open 3D window)"
fi
echo "    - Stop command: scripts/e2e_down.sh"
echo "============================================================"
