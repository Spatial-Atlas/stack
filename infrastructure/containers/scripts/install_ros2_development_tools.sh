#!/usr/bin/env bash

set -euo pipefail

# Install rosbag tools
PIP_BREAK_SYSTEM_PACKAGES=1 pip3 install rosbags
