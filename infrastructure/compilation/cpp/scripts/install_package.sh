#!/bin/bash
# Script to install a single CMake package given its build directory

# Enable strict error handling: exit on any error
set -e

# Check if the build directory is provided
if [ -z "$1" ]; then
    echo "❌ Error: No build directory provided."
    echo "Usage: $0 <build_directory>"
    exit 1
fi

# Get the build directory
BUILD_DIR="$1"

# Check if the directory contains CMakeCache.txt (indicating a valid CMake build directory)
if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
    echo "❌ Error: Invalid build directory. No CMakeCache.txt found in $BUILD_DIR."
    exit 1
fi

# Install the package
echo "📦 Installing package: $BUILD_DIR"
cmake --install "$BUILD_DIR"

# Print success message
echo "✅ Package installed: $BUILD_DIR"