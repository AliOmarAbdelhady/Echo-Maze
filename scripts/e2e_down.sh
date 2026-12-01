#!/usr/bin/env bash
# Stop only processes and the container created by scripts/e2e_up.sh.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="$ROOT/logs"
PID_DIR="$LOG_DIR/e2e-pids"
CONTAINER="echomaze-e2e-gazebo"

if [[ -d "$PID_DIR" ]]; then
  shopt -s nullglob
  for pid_file in "$PID_DIR"/*.pid; do
    pid="$(cat "$pid_file" 2>/dev/null || true)"
    [[ "$pid" =~ ^[0-9]+$ ]] || continue
    # Every host component is launched in a dedicated session/process group.
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  for pid_file in "$PID_DIR"/*.pid; do
    pid="$(cat "$pid_file" 2>/dev/null || true)"
    [[ "$pid" =~ ^[0-9]+$ ]] || continue
    for _ in {1..30}; do
      kill -0 -- "-$pid" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL -- "-$pid" 2>/dev/null || true
  done
fi

if command -v docker >/dev/null 2>&1 && docker container inspect "$CONTAINER" >/dev/null 2>&1; then
  docker rm -f "$CONTAINER" >/dev/null
fi
if command -v xhost >/dev/null 2>&1; then
  xhost -SI:localuser:root >/dev/null 2>&1 || true
fi
# Ensure lingering ports are freed
fuser -k 8080/tcp 5000/tcp 5001/tcp 5173/tcp 6000/udp 6001/udp 2>/dev/null || true
rm -rf "$PID_DIR" 
echo "[e2e] E2E-owned processes and container stopped; logs preserved in $LOG_DIR (previous in $LOG_DIR/prev)"
