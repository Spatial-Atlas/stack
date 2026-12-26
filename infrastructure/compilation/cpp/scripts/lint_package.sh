#!/bin/bash
# Script to perform linting using clang-tidy
# This script checks for code quality and potential issues in C++ source files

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

# Check if run-clang-tidy is available
if ! command -v run-clang-tidy &> /dev/null; then
    echo "⚠️  Linting: 'run-clang-tidy' not found, please install it to proceed"
    exit 1
fi

# Check if compile_commands.json exists in the specified build directory
COMPILE_COMMANDS_PATH="$PACKAGE_BUILD_DIR/compile_commands.json"
if [ ! -f "$COMPILE_COMMANDS_PATH" ]; then
    echo "⚠️  Linting: '$COMPILE_COMMANDS_PATH' not found"
    exit 1
fi

echo "🔍 Linting..."
run-clang-tidy -p "$PACKAGE_BUILD_DIR" -j "$(nproc)" -quiet '.*\.(c|cc|cpp|cxx|h|hpp)$' 2>/dev/null
echo " ✅ Linting complete"
