#!/bin/bash
# Script to build all CMake packages in the monorepo
# Runs all builds from the monorepo root directory# Calls build.sh, format.sh, and lint.sh for each package

# Enable strict error handling: exit on any error
set -e

# Get the monorepo root (default to current directory if not specified)
MONOREPO_ROOT="${1:-.}"

## Build type flag (default to Release if not specified)
BUILD_TYPE="${2:-Release}"

# Enable/disable installation (set to 0 to disable)
INSTALL="${3:-1}"

# Enable/disable tests (set to 0 to disable)
RUN_TESTS="${4:-1}"

# Enable/disable formatter (set to 0 to disable)
RUN_FORMATTER="${5:-1}"

# Enable/disable linter (set to 0 to disable)
RUN_LINTER="${6:-1}"

# Allow passing a selection list of packages to build
PACKAGE_SELECTION_LIST="${7:-}"

## Get the number of threads for parallel build (default to 4 if not specified)
MAX_NUMBER_THREADS="${8:-4}"

# Define workspace directories
SOURCE_DIR="${HOME}/workspace/source"
BUILD_DIR="${HOME}/workspace/build/plain_ws/build"
INSTALL_DIR="${HOME}/workspace/build/plain_ws/install"

# Paths to the helper scripts
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_SCRIPT="$SCRIPT_DIR/cpp/scripts/build_package.sh"
FORMAT_SCRIPT="$SCRIPT_DIR/cpp/scripts/format_package.sh"
LINT_SCRIPT="$SCRIPT_DIR/cpp/scripts/lint_package.sh"
TEST_SCRIPT="$SCRIPT_DIR/cpp/scripts/test_package.sh"
INSTALL_SCRIPT="$SCRIPT_DIR/cpp/scripts/install_package.sh"

# Convert monorepo root to absolute path for consistent path handling
MONOREPO_ROOT="$(cd "$MONOREPO_ROOT" && pwd)"
echo "📁 Monorepo root: $MONOREPO_ROOT"
echo "🏗️  Build type: $BUILD_TYPE"

# Print status message showing where we're scanning for CMakeLists.txt files
echo "🔍 Looking for packages in $MONOREPO_ROOT/..."

# If PACKAGE_SELECTION_LIST isn't empty, echo the list
if [ -n "$PACKAGE_SELECTION_LIST" ]; then
    echo "📋 Selected packages: $PACKAGE_SELECTION_LIST"
fi

# Function to check if a package is in the selection list
is_package_selected() {
    local package="$1"
    if [ -z "$PACKAGE_SELECTION_LIST" ]; then
        return 0  # No selection list provided, build all packages
    fi
    for selected_package in $PACKAGE_SELECTION_LIST; do
        if [[ "$package" == "$selected_package" ]]; then
            return 0
        fi
    done
    return 1
}

# Function to check if a package is a ROS package
is_ros_package() {
    local package_dir="$1"
    if [ -f "$package_dir/package.xml" ]; then
        return 0  # It's a ROS package
    fi
    return 1
}

# Function to collect all non-ROS packages
collect_non_ros_packages() {
    declare -A package_dirs
    while IFS= read -r cmake_file; do
        package_dir=$(dirname "$cmake_file")
        package_name=$(basename "$package_dir")

        # Skip ROS packages
        if is_ros_package "$package_dir"; then
            continue
        fi

        # Add to the package_dirs map
        package_dirs["$package_name"]="$package_dir"
    done < <(find "$MONOREPO_ROOT" -name "CMakeLists.txt" -type f)

    # Return associative array
    echo "$(declare -p package_dirs)"
}

# Function to sort packages based on PACKAGE_SELECTION_LIST
sort_packages() {
    local -n package_dirs_ref=$1
    local sorted_list=()

    if [ -n "$PACKAGE_SELECTION_LIST" ]; then
        for selected_package in $PACKAGE_SELECTION_LIST; do
            if [ -n "${package_dirs_ref[$selected_package]}" ]; then
                sorted_list+=("$selected_package")
            fi
        done
    else
        for package_name in "${!package_dirs_ref[@]}"; do
            sorted_list+=("$package_name")
        done
    fi

    # Return sorted list as newline-separated values
    printf "%s\n" "${sorted_list[@]}"
}

# Collect all non-ROS packages
package_dirs=$(collect_non_ros_packages)
eval "$package_dirs"

# Sort packages based on PACKAGE_SELECTION_LIST
sorted_packages=$(sort_packages package_dirs)

# Process packages in sorted order
for package_name in $sorted_packages; do
    package_dir="${package_dirs[$package_name]}"

    echo ""
    echo "📦 Processing package: $package_name"

    # If there's a 'build' folder for this package, delete it
    package_build_dir="$BUILD_DIR/$package_name"
    if [ -d "$package_build_dir" ]; then
        echo "🗑️  Removing existing build directory: $package_build_dir"
        rm -r "$package_build_dir"
    fi

    # Run formatter
    if [ "$RUN_FORMATTER" -eq 1 ]; then
        bash "$FORMAT_SCRIPT" "$package_dir"
    fi

    # Run build
    bash "$BUILD_SCRIPT" "$package_dir" "$BUILD_DIR" "$BUILD_TYPE" "$RUN_TESTS" "$INSTALL_DIR" "$MAX_NUMBER_THREADS"

    # Run linter
    if [ "$RUN_LINTER" -eq 1 ]; then
        bash "$LINT_SCRIPT" "$package_dir" "$BUILD_DIR"
    fi

    # Run tests
    if [ "$RUN_TESTS" -eq 1 ]; then
        bash "$TEST_SCRIPT" "$package_dir" "$BUILD_DIR"
    fi

    # Install package
    if [ "$INSTALL" -eq 1 ]; then
        bash "$INSTALL_SCRIPT" "$package_build_dir"
    fi

    echo "☑️  Package processed: $package_dir"
done

# Print final status message
echo ""
echo "🏆 All packages processed!"