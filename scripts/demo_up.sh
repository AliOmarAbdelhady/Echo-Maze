#!/usr/bin/env bash
# ==============================================================================
# demo_up.sh - One-command interactive demo for EchoMaze
#
# Launches the complete interactive stack:
# - Gazebo Harmonic 3D simulation with desktop GUI window
# - ROS 2 Jazzy bridge and sensor adapter
# - ESP32 firmware native simulator
# - Autonomous brain node
# - UI bridge REST/WebSocket gateway (:8080)
# - Interactive Web UI (:5173)
#
# Options:
#   --size N|ROWSxCOLS       Maze dimension(s), each side 3..16 (default 8)
#   --seed N                Maze seed integer (default 42)
#   --exit ROW,COL,SIDE     Carve border exit for ESCAPE mode (e.g. 3,3,E; never the start cell 0,0)
#   --lan                   Bind web app to 0.0.0.0 for LAN/mobile access
#
# Stop with: scripts/e2e_down.sh
# ==============================================================================
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$ROOT/scripts/e2e_up.sh" --web --gui "$@"
