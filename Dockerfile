# Bones Autonomous UAV Simulation — Reproducible Container
# Supports ROS 2 Jazzy (default Docker image) or Lyrical via build-arg ROS_DISTRO
ARG ROS_DISTRO=jazzy
FROM osrf/ros:${ROS_DISTRO}-desktop

ARG ROS_DISTRO=jazzy
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=${ROS_DISTRO}
ENV BONES_ROOT=/ws/Bones
ENV GZ_SIM_RESOURCE_PATH=/ws/Bones/assets/models
ENV SDF_PATH=/ws/Bones/assets/models

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-numpy python3-opencv python3-pytest \
    python3-colcon-common-extensions \
    ros-${ROS_DISTRO}-ros-gz-bridge ros-${ROS_DISTRO}-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages pytest-cov PySide6

WORKDIR /ws/Bones
COPY . /ws/Bones

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build --symlink-install --packages-select bones_interfaces bones_cpp bones_sim

CMD ["bash", "-lc", "source /opt/ros/${ROS_DISTRO}/setup.bash && source install/setup.bash && colcon test --packages-select bones_cpp && pytest -v tests/"]
