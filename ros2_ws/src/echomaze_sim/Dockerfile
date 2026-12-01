# EchoMaze Simulation Dockerfile: Consolidated on top of echomaze-sim:jazzy base
FROM echomaze-sim:jazzy

# Set up simulation workspace
WORKDIR /workspace

# Source ROS 2 setup automatically
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

# Expose GZ simulation resource path
ENV GZ_SIM_RESOURCE_PATH=/workspace:/workspace/ros2_ws/src/echomaze_sim/models

# Default command runs the simulation launcher script
CMD ["/bin/bash", "/workspace/scripts/sim_up.sh"]
