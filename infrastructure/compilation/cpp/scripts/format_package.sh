#!/bin/bash
# Script to format C++ source files using clang-format

# Enable strict error handling: exit on any error
set -e

# Get the directory to format (default to current directory if not specified)
FORMAT_DIR="${1:-.}"

# Check if clang-format is available
if ! command -v clang-format &> /dev/null; then
    echo "⚠️  Formatting: 'clang-format' not found, please install it."
    exit 1
fi

echo "✨ Formatting C++ files in directory: $FORMAT_DIR"

# Find all C++ files (.cpp, .hpp, .h, .cc, .cxx) and format them in-place
find "$FORMAT_DIR" \( -name "*.cpp" -o -name "*.hpp" -o -name "*.h" -o -name "*.cc" -o -name "*.cxx" \) -not -path "*/build/*" | while read -r src_file; do
    echo "     File: $src_file"
    clang-format -i "$src_file"
done

echo " ✅ Formatting complete"