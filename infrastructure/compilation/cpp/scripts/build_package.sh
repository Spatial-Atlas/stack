#!/bin/bash
# Script to compile the code using CMake
# Sets up the environment, configures the build, and builds the project

# Fetch execution flags

## Enable strict error handling: exit on any error
set -e

## Get the source directory (default to current directory if not specified)
SOURCE_DIR="${1:-.}"

## Get the build directory name (default to 'build' if not specified)
BUILD_DIR="${2:-build}"

## Build type flag (default to Release if not specified)
BUILD_TYPE="${3:-Release}"

## Get the run tests flag (default to 0 if not specified)
RUN_TESTS="${4:-0}"

## Get the install directory (default to '/usr/local' if not specified)
INSTALL_DIR="${5:-/usr/local}"

## Get the number of threads for parallel build (default to 2 if not specified)
MAX_NUMBER_THREADS="${6:-2}"

## If a toolchain file is specified in the environment, add it to the cmake command
TOOLCHAIN_FILE="${CMAKE_TOOLCHAIN_FILE:-}"

## Convert source directory to absolute path for consistent path handling
SOURCE_DIR="$(cd "$SOURCE_DIR" && pwd)"

## Extract package name from source directory
PACKAGE_NAME=$(basename "$SOURCE_DIR")

## Define the package build directory
PACKAGE_BUILD_DIR=${BUILD_DIR}/${PACKAGE_NAME}

## Initialize the CMake command with configuration flag and build output directory.
## Set the generator explicitly to keep builds deterministic.
CMAKE_CONFIG_CMD="cmake -G Ninja -B $PACKAGE_BUILD_DIR"

# Build compile commands
echo "⚙️  Building $PACKAGE_NAME..."
## Add toolchain file if specified
if [ -n "$TOOLCHAIN_FILE" ]; then
    echo "  🛠️  Toolchain config: $TOOLCHAIN_FILE"
    CMAKE_CONFIG_CMD="$CMAKE_CONFIG_CMD -DCMAKE_TOOLCHAIN_FILE=$TOOLCHAIN_FILE"
fi

## Add the source directory flag pointing to the CMakeLists.txt location
CMAKE_CONFIG_CMD="$CMAKE_CONFIG_CMD -S $SOURCE_DIR"
## Add the run tests flag
CMAKE_CONFIG_CMD="$CMAKE_CONFIG_CMD -DCMAKE_BUILD_TYPE=$BUILD_TYPE -DBUILD_TESTING=$RUN_TESTS"
## Add the install directory
CMAKE_CONFIG_CMD="$CMAKE_CONFIG_CMD -DCMAKE_INSTALL_PREFIX=$INSTALL_DIR"

## Prepare the build command
CMAKE_BUILD_CMD="cmake --build $PACKAGE_BUILD_DIR --parallel $MAX_NUMBER_THREADS"

# Execute build
## Execute the cmake configuration command
if ! eval "$CMAKE_CONFIG_CMD"; then
    echo "❌ Configuration failed"
    exit 1
fi

## Execute the actual build using the generated build system
if ! eval "$CMAKE_BUILD_CMD"; then
    echo "❌ Build failed"
    exit 1
fi

echo " ✅ Build successful for $PACKAGE_NAME"
