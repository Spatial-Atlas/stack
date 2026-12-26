#!/bin/bash

echo "USER=${USER}"

SOURCE_DIR="${HOME}/workspace/source/"
WORKSPACE_DIR="${HOME}/workspace/build/ros1_ws"
ROS_SYMLINK_PATH="${WORKSPACE_DIR}/src/ros"
ROS_VARS_FILE="source /opt/ros/noetic/setup.bash"

eval $ROS_VARS_FILE

mkdir -p ${WORKSPACE_DIR}/src

# Check if the symbolic link already exists before creating it
if [ ! -L "${ROS_SYMLINK_PATH}" ]; then
    ln -sfn ${HOME}/workspace/source/middleware/ros ${ROS_SYMLINK_PATH}
else
    echo "Symbolic link ${ROS_SYMLINK_PATH} already exists."
fi

cd ${WORKSPACE_DIR}
catkin init
catkin config -DCMAKE_BUILD_TYPE=RelWithDebInfo \
              -DBUILD_SHARED_LIBS=OFF \
              -DCMAKE_TOOLCHAIN_FILE=${SOURCE_DIR}/infrastructure/compilation/cpp/toolchain.cmake \
              --extend /opt/ros/noetic \
              --skip pointmatcher_ros1 slam_ros1 \
              --install
cd -

# Sourcing of ROS1 variables
if ! grep -Fxq "$ROS_VARS_FILE" "${HOME}/.bashrc"; then
    echo "$ROS_VARS_FILE" >> "${HOME}/.bashrc"
fi