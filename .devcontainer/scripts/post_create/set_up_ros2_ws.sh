#!/bin/bash

echo "USER=${USER}"

WORKSPACE_DIR="${HOME}/workspace/build/ros2_ws"
ROS_SYMLINK_PATH="${WORKSPACE_DIR}/src/ros"
ROS_VARS_FILE="source /opt/ros/jazzy/setup.bash"

eval $ROS_VARS_FILE

mkdir -p ${WORKSPACE_DIR}/src

# Check if the symbolic link already exists before creating it
if [ ! -L "${ROS_SYMLINK_PATH}" ]; then
    ln -sfn ${HOME}/workspace/source/middleware/ros ${ROS_SYMLINK_PATH}
else
    echo "Symbolic link ${ROS_SYMLINK_PATH} already exists."
fi

# Generate colcon_defaults.yaml into the workspace from environment variables
export CMAKE_TOOLCHAIN_FILE="${CMAKE_TOOLCHAIN_FILE:-${HOME}/workspace/source/infrastructure/compilation/cpp/toolchain.cmake}"
COLCON_DEFAULTS_TEMPLATE="${HOME}/workspace/source/infrastructure/compilation/ros2/colcon_defaults.yaml.in"
envsubst < "${COLCON_DEFAULTS_TEMPLATE}" > "${WORKSPACE_DIR}/colcon_defaults.yaml"

# Initialize the workspace
cd ${WORKSPACE_DIR}
colcon info
cd -

# RMW configuration
RMW_CONFIG="export RMW_IMPLEMENTATION=rmw_zenoh_cpp"
if ! grep -Fxq "$RMW_CONFIG" "${HOME}/.bashrc"; then
    echo "$RMW_CONFIG" >> "${HOME}/.bashrc"
fi

# Sourcing of ROS2 variables
if ! grep -Fxq "$ROS_VARS_FILE" "${HOME}/.bashrc"; then
    echo "$ROS_VARS_FILE" >> "${HOME}/.bashrc"
fi

# Sourcing of ROS2 workspace variables
ROS_WS_VARS_FILE="source ${WORKSPACE_DIR}/install/setup.bash"
if ! grep -Fxq "$ROS_WS_VARS_FILE" "${HOME}/.bashrc"; then
    echo "$ROS_WS_VARS_FILE" >> "${HOME}/.bashrc"
fi

# Logging configuration
LOGGING_CONFIG_COLORIZATION="export RCUTILS_COLORIZED_OUTPUT=1"
if ! grep -Fxq "$LOGGING_CONFIG_COLORIZATION" "${HOME}/.bashrc"; then
    echo "$LOGGING_CONFIG_COLORIZATION" >> "${HOME}/.bashrc"
fi