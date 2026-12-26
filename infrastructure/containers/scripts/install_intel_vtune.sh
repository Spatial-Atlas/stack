#!/usr/bin/env bash

set -euo pipefail

### Intel VTune
apt install -y --no-install-recommends \
    xdg-utils \
    pkg-config \
    wget \
    gnupg2

wget -qO - https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB \
    | gpg --dearmor | tee /usr/share/keyrings/oneapi-archive-keyring.gpg > /dev/null
echo "deb [signed-by=/usr/share/keyrings/oneapi-archive-keyring.gpg] https://apt.repos.intel.com/oneapi all main" \
    | tee /etc/apt/sources.list.d/oneAPI.list
apt update
apt install -y --no-install-recommends \
    intel-oneapi-vtune \
    libasound2t64
