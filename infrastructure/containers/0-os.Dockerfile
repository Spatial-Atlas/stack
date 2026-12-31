# syntax=docker/dockerfile:1.7
ARG BASE_IMAGE
ARG TARGET_HARDWARE

FROM ${BASE_IMAGE:-nvidia/cuda:13.1.0-devel-ubuntu24.04} AS platform-amd64-generic

FROM ${BASE_IMAGE:-nvcr.io/nvidia/l4t-base:r36.2.0} AS platform-arm64-jetson

FROM platform-${TARGETARCH}-${TARGET_HARDWARE} AS os-stage
ARG TARGETARCH

# Set non-interactive mode for apt
ENV DEBIAN_FRONTEND=noninteractive

# BuildKit creates a persistent cache directory (keyed to the build) and mounts it at /var/cache/apt
# only for that RUN step. APT stores downloaded package archives there, so on the next build Docker 
# can reuse them instead of downloading again.
# Update package lists and upgrade installed packages
RUN --mount=type=cache,target=/var/cache/apt apt-get update && apt-get upgrade -y

## Install system monitoring tools
RUN apt install -y --no-install-recommends \
  nvtop \
  htop \
  btop \
  nload \
  bash-completion

# Create sa-user with UID/GID 1000, the common first-user IDs on Linux hosts,
# so bind-mounted workspace files have matching ownership on those hosts.
# Ubuntu 24.04 base images may already assign these IDs to the ubuntu account.
# Leaving it in place would give sa-user different IDs and prevent Dev Containers
# from remapping sa-user to a host UID of 1000, causing workspace write failures.
# Remove that account first, then explicitly reserve both IDs for sa-user.
# Reference: https://github.com/devcontainers/images/issues/1056
# Jetson base images may not contain that account; only remove it when present.
# updateRemoteUserUID in devcontainer.json still handles hosts with other IDs.
# `-m` creates /home/sa-user and `-s /bin/bash` sets Bash as login shell.
RUN apt-get update && apt-get install -y sudo
RUN if getent passwd ubuntu > /dev/null; then \
        userdel -r ubuntu; \
    fi \
    && if getent passwd 1000 > /dev/null || getent group 1000 > /dev/null; then \
        echo "Error: UID or GID 1000 is already allocated after removing the ubuntu user." >&2; \
        exit 1; \
    fi \
    && groupadd --gid 1000 sa-user \
    && useradd -m -s /bin/bash --uid 1000 --gid 1000 sa-user \
    && echo "sa-user:spatialatlas" | chpasswd \
    && usermod -aG sudo sa-user

RUN rm -rf /var/lib/apt/lists/*

# Labels
LABEL description="Base company image with system monitoring tools (${TARGETARCH} micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/stack
