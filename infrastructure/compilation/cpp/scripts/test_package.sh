#!/bin/bash
# Script to run unit tests implemented in C++ using Google Test

# Enable strict error handling: exit on any error
set -e

# Get the package directory (default to current directory if not specified)
PACKAGE_DIR="${1:-.}"

# Get the build directory name (default to 'build' if not specified)
BUILD_DIR="${2:-build}"

# Convert package directory to absolute path for consistent path handling
PACKAGE_DIR="$(cd "$PACKAGE_DIR" && pwd)"
PACKAGE_NAME=$(basename "$PACKAGE_DIR")
PACKAGE_BUILD_DIR=${BUILD_DIR}/${PACKAGE_NAME}

# Check if the build directory exists
if [ ! -d "$PACKAGE_BUILD_DIR" ]; then
    echo "⚠️  Build directory '$PACKAGE_BUILD_DIR' does not exist. Please build the project first."
    exit 1
fi

# Run the tests
echo "🔍 Running unit tests..."
ctest --test-dir "$PACKAGE_BUILD_DIR" --output-on-failure

# Print success message if all tests pass
echo "✅ All unit tests passed!"