# shellcheck shell=bash
# EchoMaze ROS 2 environment hook (container version).
# Replaces the Ubuntu-host-only environments/setup_ros2.sh (an extracted rootfs + venv)
# so every script/test that sources environments/setup_ros2.sh keeps working.
# Copied to environments/setup_ros2.sh by the container entrypoint (environments/ is gitignored).
_EM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
[ -f "${_EM_ROOT}/ros2_ws/install/setup.bash" ] && source "${_EM_ROOT}/ros2_ws/install/setup.bash"
export PYTHONPATH="${_EM_ROOT}/protocol:${_EM_ROOT}/host-tools:${_EM_ROOT}/ros2_ws/src/echomaze_sim:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"   # the middleware the Ubuntu setup used
export GZ_SIM_RESOURCE_PATH="${_EM_ROOT}:${_EM_ROOT}/ros2_ws/src/echomaze_sim/models"
unset _EM_ROOT
