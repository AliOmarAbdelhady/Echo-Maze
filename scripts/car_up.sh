#!/usr/bin/env bash
# Bring up the laptop side of the REAL car: echomaze_bridge (TCP to the ESP32) +
# echomaze_brain (brain_car.launch.py, explicit cell pitch) + ui_bridge (:8080).
# Same order and health checks as scripts/e2e_up.sh, without Gazebo / native_sim.
# Never auto-arms: ARM only comes from the web/mobile ARM button (hardware/BRINGUP.md).
#
#   scripts/car_up.sh --host <car-ip|echomaze.local> [--port 5000] [--rows 4] [--cols 4]
#                     [--start-row 0] [--start-col 0] [--start-heading 0]
# Stop with scripts/car_down.sh. Logs: logs/car/*.log
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$ROOT/logs/car"
PID_DIR="$LOG_DIR/pids"
HOST="" PORT=5000 ROWS=4 COLS=4 START_ROW=0 START_COL=0 START_HEADING=0

usage() { sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; }
while (($#)); do
  case "$1" in
    --host) HOST="${2:?--host needs the car IP or echomaze.local}"; shift 2 ;;
    --port) PORT="${2:?}"; shift 2 ;;
    --rows) ROWS="${2:?}"; shift 2 ;;
    --cols) COLS="${2:?}"; shift 2 ;;
    --start-row) START_ROW="${2:?}"; shift 2 ;;
    --start-col) START_COL="${2:?}"; shift 2 ;;
    --start-heading) START_HEADING="${2:?0=N 1=E 2=S 3=W}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
[[ -n "$HOST" ]] || { echo "car_up: --host is required (car IP, or echomaze.local if mDNS resolves here)" >&2; exit 2; }
for v in "$PORT" "$ROWS" "$COLS" "$START_ROW" "$START_COL" "$START_HEADING"; do
  [[ "$v" =~ ^[0-9]+$ ]] || { echo "car_up: numeric argument expected, got '$v'" >&2; exit 2; }
done
if [[ -e "$PID_DIR/owner" ]]; then
  echo "car_up: a car stack is already running; run scripts/car_down.sh first." >&2; exit 1
fi
if [[ -e "$ROOT/logs/e2e-pids/owner" ]]; then
  echo "car_up: the simulation stack is running (ui_bridge :8080 is taken); run scripts/e2e_down.sh first." >&2; exit 1
fi
mkdir -p "$PID_DIR"
printf '%s\n' "$$" > "$PID_DIR/owner"
trap '"$ROOT/scripts/car_down.sh" >/dev/null 2>&1 || true' ERR
trap '"$ROOT/scripts/car_down.sh" >/dev/null 2>&1 || true; exit 130' INT TERM

set +u; source "$ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; set -u
export ECHOMAZE_CAR_ROOT="$ROOT" ROS_DOMAIN_ID="${ECHOMAZE_CAR_DOMAIN:-42}"
# The gateway labels its data source REAL_HARDWARE (server.initial_source).
export ECHOMAZE_SOURCE=REAL_HARDWARE

start() {
  local name="$1"; shift
  setsid bash -lc 'source "$ECHOMAZE_CAR_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID; exec "$@"' _ "$@" \
    >"$LOG_DIR/$name.log" 2>&1 &
  printf '%s\n' "$!" > "$PID_DIR/$name.pid"
}
wait_for() {
  local what="$1" timeout="$2"; shift 2
  local deadline=$((SECONDS + timeout))
  while ((SECONDS < deadline)); do
    if "$@" >/dev/null 2>&1; then echo "[car] healthy: $what"; return 0; fi
    sleep 1
  done
  echo "[car] health check timed out: $what (see logs/car/)" >&2
  return 1
}

echo "[car] Probing the car at $HOST:$PORT ..."
if ! timeout 5 bash -c "exec 3<>/dev/tcp/$HOST/$PORT" 2>/dev/null; then
  echo "[car] WARNING: cannot open TCP $HOST:$PORT yet (car off / not on Wi-Fi?). The bridge keeps retrying." >&2
fi

start echomaze_bridge "$ROOT/ros2_ws/install/echomaze_bridge/lib/echomaze_bridge/bridge_node" --ros-args \
  -p host:="$HOST" -p port:="$PORT"
wait_for echomaze_bridge 35 bash -lc "ros2 node list | grep -q '/echomaze_bridge'"

# The brain saves the maze and the car's last position here and restores them on every restart
# (they win over --rows/--cols/--start-*, which only seed the first run). Delete the file to start fresh.
STATE_FILE="$ROOT/logs/state/brain_state.json"
mkdir -p "$(dirname "$STATE_FILE")"
start echomaze_brain ros2 launch echomaze_brain brain_car.launch.py \
  maze_rows:="$ROWS" maze_cols:="$COLS" start_row:="$START_ROW" start_col:="$START_COL" \
  start_heading:="$START_HEADING" cell_pitch_m:=0.365 cell_inner_m:=0.35 \
  state_file:="$STATE_FILE" auto_resume:=true
wait_for echomaze_brain 30 bash -lc "ros2 node list | grep -q 'echomaze_brain'"

start ui_bridge "$ROOT/ros2_ws/install/echomaze_ui_bridge/lib/echomaze_ui_bridge/ui_bridge_node"
wait_for ui_bridge 30 curl -fsS http://127.0.0.1:8080/api/status

trap - ERR INT TERM
if grep -q 'CONNECTED' "$LOG_DIR/echomaze_bridge.log" 2>/dev/null; then
  echo "[car] bridge: CONNECTED to the car"
else
  echo "[car] bridge: not connected yet (it keeps retrying; watch logs/car/echomaze_bridge.log)"
fi
echo "[car] Car stack ready: ${ROWS}x${COLS} maze, start ($START_ROW,$START_COL) heading $START_HEADING"
echo "[car] Gateway :8080 · stop with scripts/car_down.sh · logs in logs/car/"
