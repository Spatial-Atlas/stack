#!/bin/bash

# References:
# https://proj.org/en/stable/install.html#compilation-and-installation-from-source-code
# https://github.com/OSGeo/PROJ/issues/1767

# Script arguments
BUILD_TYPE="${1:-Release}"
MAX_NUMBER_THREADS="${2:-4}"
TOOLCHAIN_FILE="${3:-}"

# Declare commands
PACKAGE_NAME="PROJ"
PACKAGE_TAG="9.8.0"
SOURCE_PATH="/tmp/proj"
PACKAGE_BUILD_DIR="build"
APT_INSTALL_DEPENDS_CMD="apt-get update \
                      && apt-get install -y \
                            libsqlite3-dev \
                            libtiff-dev \
                            sqlite3"
GIT_CLONE_CMD="git clone https://github.com/OSGeo/PROJ.git $SOURCE_PATH"
PREPARE_REPO_CMD="cd $SOURCE_PATH \
               && rm -rf $PACKAGE_BUILD_DIR \
               && git checkout $PACKAGE_TAG \
               && mkdir $PACKAGE_BUILD_DIR"
CMAKE_CONFIG_CMD="cmake -S . -B $PACKAGE_BUILD_DIR \
                -G Ninja \
                -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
                -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAIN_FILE \
                -DBUILD_TESTING=OFF \
                -DBUILD_APPS=OFF \
                -DENABLE_CURL=OFF"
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
