#!/usr/bin/env bash
# Start (idempotently) a virtual X display + VNC + noVNC so the Gazebo GUI can be
# viewed from the host browser at http://127.0.0.1:6080/vnc.html
#   echomaze-gui start | stop | status
set -u
DISPLAY_NUM="${ECHOMAZE_GUI_DISPLAY:-:99}"
GEOMETRY="${ECHOMAZE_GUI_GEOMETRY:-1600x900x24}"
LOG=/tmp/echomaze-gui
mkdir -p "$LOG"
running() { pgrep -f "$1" >/dev/null 2>&1; }
case "${1:-start}" in
  start)
    running "Xvfb ${DISPLAY_NUM}" || { Xvfb "${DISPLAY_NUM}" -screen 0 "${GEOMETRY}" -nolisten tcp +extension GLX >"$LOG/xvfb.log" 2>&1 & sleep 1; }
    export DISPLAY="${DISPLAY_NUM}"
    running "fluxbox" || { fluxbox >"$LOG/fluxbox.log" 2>&1 & }
    running "x11vnc .*-rfbport 5900" || { x11vnc -display "${DISPLAY_NUM}" -forever -shared -nopw -localhost -rfbport 5900 -quiet >"$LOG/x11vnc.log" 2>&1 & sleep 1; }
    running "websockify.*6080" || { websockify --web /usr/share/novnc 6080 localhost:5900 >"$LOG/novnc.log" 2>&1 & }
    sleep 1
    echo "[gui] DISPLAY=${DISPLAY_NUM}; open http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale"
    ;;
  stop)
    pkill -f "websockify.*6080" ; pkill -f "x11vnc .*-rfbport 5900"; pkill -x fluxbox; pkill -f "Xvfb ${DISPLAY_NUM}"
    echo "[gui] stopped" ;;
  status)
    for p in "Xvfb ${DISPLAY_NUM}" fluxbox "x11vnc .*-rfbport 5900" "websockify.*6080"; do
      running "$p" && echo "up:   $p" || echo "down: $p"; done ;;
  *) echo "usage: echomaze-gui start|stop|status" >&2; exit 2 ;;
esac
