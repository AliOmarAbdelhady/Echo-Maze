# EchoMaze dev image (macOS / Apple Silicon friendly, also works on Linux amd64/arm64)
#
# One container runs the whole Linux side of the stack:
#   Gazebo Harmonic + ros_gz bridge, echomaze_sim adapter, ESP32 native_sim firmware,
#   echomaze_bridge, echomaze_brain, echomaze_ui_bridge (:8080)
# plus an optional browser-viewable desktop (Xvfb + noVNC on :6080) for the Gazebo GUI.
#
# Lean on purpose: ros-base (not desktop-full) + only what the product stack imports.
# The web app and Expo mobile app run natively on the host (pnpm), not in here.
#
# Build:  docker build -t echomaze-dev:jazzy -t echomaze-sim:jazzy -f docker/Dockerfile docker
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
      # Gazebo Harmonic + ROS bridge (pulls the gz vendor packages)
      ros-jazzy-ros-gz-bridge \
      ros-jazzy-ros-gz-sim \
      ros-jazzy-ros-gz-interfaces \
      ros-jazzy-rmw-cyclonedds-cpp \
      # Python runtime deps available as debs
      python3-numpy \
      python3-pip \
      python-is-python3 \
      python3-venv \
      # native_sim firmware build (PlatformIO "native" platform uses the system g++)
      build-essential \
      git \
      # tools the stack scripts call (ss, fuser, pgrep, curl, nc)
      iproute2 \
      psmisc \
      procps \
      curl \
      netcat-openbsd \
      # software OpenGL/EGL for headless gpu_lidar rendering + GUI
      libgl1-mesa-dri \
      libglx-mesa0 \
      libegl-mesa0 \
      libegl1 \
      libgl1 \
      mesa-utils \
      # browser-viewable desktop for the Gazebo GUI
      xvfb \
      x11vnc \
      x11-xserver-utils \
      fluxbox \
      novnc \
      python3-websockify \
    && rm -rf /var/lib/apt/lists/*

# Python deps not packaged (or too old) in Ubuntu noble. Installed into the system
# interpreter so rclpy and these share one python3 (container-only, so this is safe).
# --ignore-installed: debs (pluggy, typing_extensions, ...) have no RECORD file, so pip
# cannot uninstall them; the newer copies land in /usr/local and simply take precedence.
RUN pip3 install --break-system-packages --ignore-installed \
      "pytest>=8.0" "fastapi>=0.110" "uvicorn>=0.29" "pydantic>=2.6" "httpx>=0.27" \
      "pytest-asyncio>=0.23" "jsonschema>=4.20" "requests>=2.31" "websockets>=13"

# PlatformIO in its own venv; its package cache lives in a named volume (/root/.platformio)
RUN python3 -m venv /opt/pio && /opt/pio/bin/pip install "platformio>=6.1" \
    && ln -s /opt/pio/bin/pio /usr/local/bin/pio \
    && ln -s /opt/pio/bin/platformio /usr/local/bin/platformio

COPY entrypoint.sh /usr/local/bin/echomaze-entrypoint
COPY gui.sh /usr/local/bin/echomaze-gui
RUN chmod +x /usr/local/bin/echomaze-entrypoint /usr/local/bin/echomaze-gui \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo '[ -f /workspace/environments/setup_ros2.sh ] && source /workspace/environments/setup_ros2.sh >/dev/null 2>&1' >> /root/.bashrc

ENV ECHOMAZE_IN_CONTAINER=1 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    GZ_SIM_RESOURCE_PATH=/workspace:/workspace/ros2_ws/src/echomaze_sim/models \
    QT_QPA_PLATFORM=offscreen

WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/echomaze-entrypoint"]
CMD ["sleep", "infinity"]
