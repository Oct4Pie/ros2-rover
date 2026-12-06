FROM ros:jazzy-ros-base AS dependencies
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential can-utils git iproute2 kmod libeigen3-dev mesa-utils xvfb xauth \
    python3-pytest python3-mypy python3-venv ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-ament-cmake-clang-format ros-jazzy-ament-cmake-gtest \
    ros-jazzy-launch-testing-ament-cmake ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-robot-localization ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

FROM dependencies AS ruff
RUN python3 -m venv /opt/rover-lint && /opt/rover-lint/bin/pip install --no-cache-dir ruff==0.11.13

FROM dependencies
RUN apt-get update && apt-get upgrade -y --with-new-pkgs \
    && apt-get install -y --no-install-recommends \
    python3-hypothesis ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
COPY --from=ruff /opt/rover-lint/bin/ruff /usr/local/bin/ruff
WORKDIR /ws
ENV LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
COPY scripts/ros-entrypoint.sh /usr/local/bin/rover-entrypoint
COPY scripts/load-vcan.sh /usr/local/bin/rover-load-vcan
ENTRYPOINT ["/usr/local/bin/rover-entrypoint"]
CMD ["bash"]
