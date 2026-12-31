# syntax=docker/dockerfile:1.7
# The build script selects the matching base image for each target.
ARG BASE_IMAGE
ARG TARGET_HARDWARE

FROM ${BASE_IMAGE} AS platform-amd64-generic
ARG ARG_ROS_DISTRO=jazzy

FROM ${BASE_IMAGE} AS platform-arm64-jetson
ARG ARG_ROS_DISTRO=humble

FROM platform-${TARGETARCH}-${TARGET_HARDWARE} AS middleware-ros2-stage
ARG TARGETARCH

# Set non-interactive mode for apt
ENV DEBIAN_FRONTEND=noninteractive

# Set ROS_DISTRO variable
ENV ROS_DISTRO=${ARG_ROS_DISTRO}

# Set locale settings
RUN apt update && \
    apt install -y --no-install-recommends locales && \
    locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 && \
    export LANG=en_US.UTF-8 && \
    locale

# Ensure 'universe' repository is enabled
RUN apt install -y --no-install-recommends software-properties-common && \
    add-apt-repository universe

RUN apt update && \
    apt install -y --no-install-recommends curl gnupg2 lsb-release software-properties-common && \
    export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') && \
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" && \
    dpkg -i /tmp/ros2-apt-source.deb

# Update package lists after adding ROS2 repository
RUN apt update

# Install development tools
RUN apt install -y --no-install-recommends ros-dev-tools

# Install ROS2
RUN apt install -y --no-install-recommends ros-${ROS_DISTRO}-desktop

# Initialize rosdep
RUN apt install -y --no-install-recommends python3-rosdep && \
    bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && rosdep init && rosdep update"

# Install colcon tools
RUN apt install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-colcon-clean

# Install various debugging tools
RUN apt install -y --no-install-recommends \
    ros-${ROS_DISTRO}-rqt-tf-tree \
    ros-${ROS_DISTRO}-rqt-bag \
    ros-${ROS_DISTRO}-imu-tools

# Install RMW Zenoh C++ for real-time communication
RUN apt install -y --no-install-recommends \
    ros-${ROS_DISTRO}-rmw-zenoh-cpp

# Install Foxglove Bridge
RUN apt install -y --no-install-recommends \
    ros-${ROS_DISTRO}-foxglove-bridge

# Solution depends
RUN apt install -y --no-install-recommends \
    ros-${ROS_DISTRO}-gps-msgs

# Each FROM ... AS starts a named build stage. Both variants inherit from middleware-ros2-stage.
# Use --target production or --target devel to select the output image.
FROM middleware-ros2-stage AS production

# Labels
LABEL description="ROS2 Production Container (${TARGETARCH} micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/stack

FROM middleware-ros2-stage AS devel

COPY infrastructure/containers/scripts/install_ros2_development_tools.sh /tmp/scripts/
RUN bash /tmp/scripts/install_ros2_development_tools.sh

# The ROS guide's Python node uses the SDK; the SDK also provides the Rust viewer.
# 0.39 supports Python 3.10 on the Humble/Jetson image.
RUN apt install -y --no-install-recommends python3-venv ros-${ROS_DISTRO}-sensor-msgs-py && \
    python3 -m venv --system-site-packages /opt/wayfinder-rerun && \
    /opt/wayfinder-rerun/bin/pip install 'rerun-sdk==0.39.0' && \
    ln -s /opt/wayfinder-rerun/bin/rerun /usr/local/bin/rerun

# Labels
LABEL description="ROS2 Development Container (${TARGETARCH} micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/stack
