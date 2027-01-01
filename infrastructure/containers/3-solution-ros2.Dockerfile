# syntax=docker/dockerfile:1.7
ARG BASE_IMAGE

# Install dependencies once so both the builder and the solution can use them.
FROM ${BASE_IMAGE} AS dependencies
USER root
RUN --mount=type=bind,source=middleware/ros,target=/tmp/ros-source \
    rosdep update && \
    rosdep install --from-paths /tmp/ros-source --ignore-src --rosdistro "${ROS_DISTRO}" -y

# Create build workspace
FROM dependencies AS build
USER root
RUN mkdir -p /home/sa-user/workspace && chown sa-user:sa-user /home/sa-user/workspace
COPY --chown=sa-user:sa-user cli /home/sa-user/workspace/source/cli

# Switch to the non-root user for building and running the solution.
USER sa-user
ENV HOME=/home/sa-user

# Install the CLI from this checkout so its behavior matches workspace.toml.
RUN cargo install --locked --path /home/sa-user/workspace/source/cli
COPY --chown=sa-user:sa-user . /home/sa-user/workspace/source

# Build the solution workspace
ENV CMAKE_TOOLCHAIN_FILE=/home/sa-user/workspace/source/infrastructure/compilation/cpp/toolchain.cmake
ENV CMAKE_PREFIX_PATH=/home/sa-user/workspace/build/plain_ws/install
RUN sa workspace setup all && sa workspace build all

# Extract the install trees from the build workspace.
FROM dependencies AS solution
COPY --from=build --chown=sa-user:sa-user /home/sa-user/workspace/build/plain_ws/install /home/sa-user/workspace/build/plain_ws/install
COPY --from=build --chown=sa-user:sa-user /home/sa-user/workspace/build/ros2_ws/install /home/sa-user/workspace/build/ros2_ws/install

# Set up the solution environment
USER sa-user
ENV HOME=/home/sa-user
ENV CMAKE_PREFIX_PATH=/home/sa-user/workspace/build/plain_ws/install
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV RCUTILS_COLORIZED_OUTPUT=1
RUN printf '\nsource /opt/ros/${ROS_DISTRO}/setup.bash\nsource /home/sa-user/workspace/build/ros2_ws/install/setup.bash\n' >> "$HOME/.bashrc"

LABEL description="Spatial Atlas - Solution (ROS 2)"
LABEL org.opencontainers.image.source="https://github.com/spatial-atlas/stack"
