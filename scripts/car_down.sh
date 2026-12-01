#!/usr/bin/env bash
# Stop only the processes started by scripts/car_up.sh (logs are kept in logs/car/).
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PID_DIR="$ROOT/logs/car/pids"
if [[ -d "$PID_DIR" ]]; then
  shopt -s nullglob
  for f in "$PID_DIR"/*.pid; do
    pid="$(cat "$f" 2>/dev/null || true)"; [[ "$pid" =~ ^[0-9]+$ ]] || continue
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  for f in "$PID_DIR"/*.pid; do
    pid="$(cat "$f" 2>/dev/null || true)"; [[ "$pid" =~ ^[0-9]+$ ]] || continue
    for _ in {1..30}; do kill -0 -- "-$pid" 2>/dev/null || break; sleep 0.1; done
    kill -KILL -- "-$pid" 2>/dev/null || true
  done
  rm -rf "$PID_DIR"
fi
echo "[car] car stack stopped; logs kept in $ROOT/logs/car/"
