# Bones Autonomous UAV Simulation — Reproducible Container
# Targets Ubuntu 24.04/26.04 + ROS 2 + Gazebo Sim (headless/CI & Foxglove observability)
FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV BONES_ROOT=/ws/Bones
ENV GZ_SIM_RESOURCE_PATH=/ws/Bones/assets/models
ENV SDF_PATH=/ws/Bones/assets/models

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-numpy python3-opencv python3-pytest \
    python3-colcon-common-extensions \
    ros-jazzy-ros-gz-bridge ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages pytest-cov PySide6

WORKDIR /ws/Bones
COPY . /ws/Bones

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --symlink-install

CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source install/setup.bash && pytest -v tests/"]
