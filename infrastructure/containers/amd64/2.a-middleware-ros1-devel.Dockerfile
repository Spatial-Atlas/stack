# syntax=docker/dockerfile:1.7
ARG BASE_IMAGE=spatial-atlas/foundation/base-devel-amd64:latest
FROM ${BASE_IMAGE}

# Set non-interactive mode for apt
ENV DEBIAN_FRONTEND=noninteractive

RUN apt update && apt install -y --no-install-recommends \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common

# Set up sources.list for ROS packages
RUN add-apt-repository ppa:ros-for-jammy/noble

# Update package lists
RUN apt update

# Install ROS Noetic desktop
RUN apt install -y --no-install-recommends \
    ros-noetic-desktop \
    python3-rosdep

# Initialize rosdep
RUN bash -c "source /opt/ros/noetic/setup.bash && rosdep init && rosdep update"

# Install catkin tools
RUN pip3 install catkin_tools --break-system-packages

# Install rosbag tools
RUN pip3 install rosbags --break-system-packages

# Labels
LABEL description="ROS1 Development Container (amd64 micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/monorepo
