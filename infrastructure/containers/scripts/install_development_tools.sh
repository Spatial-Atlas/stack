#!/usr/bin/env bash

set -euo pipefail

target_arch="$1"

## Install debuggers and other tools
apt install -y --no-install-recommends \
    gdb \
    lldb \
    valgrind

## Install data visualizers
apt install -y --no-install-recommends \
    cloudcompare

## Benchmarking
apt install -y --no-install-recommends libbenchmark-dev

## Python
### pip
apt install -y --no-install-recommends \
    python3-dev \
    python3-pip

### Install UV
apt install -y --no-install-recommends \
    ca-certificates \
    curl
curl -LsSf https://astral.sh/uv/install.sh | sh

## Profilers
if [[ "$target_arch" == amd64 ]]; then
    bash /tmp/scripts/install_intel_vtune.sh
fi
