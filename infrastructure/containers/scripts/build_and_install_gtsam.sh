#!/bin/bash

# Reference: https://gtsam.org/build/

# Script arguments
BUILD_TYPE="${1:-Release}"
MAX_NUMBER_THREADS="${2:-4}"
TOOLCHAIN_FILE="${3:-}"

# Declare commands
PACKAGE_NAME="GTSAM"
PACKAGE_TAG="4.2.1"
SOURCE_PATH="/tmp/gtsam"
PACKAGE_BUILD_DIR="build"
APT_INSTALL_DEPENDS_CMD="apt-get update \
                      && apt-get install -y \
                            libeigen3-dev \
                            libboost-all-dev \
                            libcppunit-dev \
                            libeigen3-dev \
                            libtbb-dev"
# Build flags: https://github.com/borglab/gtsam/blob/4.2/cmake/HandleGeneralOptions.cmake#L37
GIT_CLONE_CMD="git clone https://github.com/spatial-atlas/gtsam.git $SOURCE_PATH"
PREPARE_REPO_CMD="cd $SOURCE_PATH \
               && rm -rf $PACKAGE_BUILD_DIR \
               && git checkout $PACKAGE_TAG \
               && mkdir $PACKAGE_BUILD_DIR"
CMAKE_CONFIG_CMD="cmake -S . -B $PACKAGE_BUILD_DIR \
                    -G Ninja \
                    -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
                    -DGTSAM_USE_SYSTEM_EIGEN=ON \
                    -DGTSAM_POSE3_EXPMAP=ON \
                    -DGTSAM_ROT3_EXPMAP=ON \
                    -DGTSAM_USE_QUATERNIONS=ON \
                    -DGTSAM_WITH_TBB=ON \
                    -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
                    -DGTSAM_BUILD_WITH_CCACHE=ON \
                    -DGTSAM_BUILD_TESTS=OFF \
                    -DGTSAM_BUILD_UNSTABLE=OFF \
                    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
                    -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAIN_FILE"
CMAKE_BUILD_CMD="cmake --build $PACKAGE_BUILD_DIR --parallel $MAX_NUMBER_THREADS"
CMAKE_INSTALL_CMD="cmake --install $PACKAGE_BUILD_DIR"

# Run commands with error handling
if ! eval "$APT_INSTALL_DEPENDS_CMD"; then
    echo "❌ Installing dependencies failed"
    exit 1
fi

if [ ! -d "$SOURCE_PATH" ]; then
  if ! eval "$GIT_CLONE_CMD"; then
      echo "❌ Cloning $PACKAGE_NAME repository failed"
      exit 1
  fi
else 
  echo "📁 $PACKAGE_NAME source already exists at $SOURCE_PATH, skipping clone"
fi

if ! eval "$PREPARE_REPO_CMD"; then
      echo "❌ Preparing $PACKAGE_NAME repository failed"
      exit 1
fi

if ! eval "$CMAKE_CONFIG_CMD"; then
    echo "❌ Configuration failed for $PACKAGE_NAME"
    exit 1
fi

if ! eval "$CMAKE_BUILD_CMD"; then
    echo "❌ Build failed for $PACKAGE_NAME"
    exit 1
fi

if ! eval "$CMAKE_INSTALL_CMD"; then
    echo "❌ Installation failed for $PACKAGE_NAME"
    exit 1
fi

echo " ✅ Installation successful for $PACKAGE_NAME $PACKAGE_TAG"
