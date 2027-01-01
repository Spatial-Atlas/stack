ARG BASE_IMAGE=ghcr.io/spatial-atlas/foundation/middleware-ros2-devel-amd64:latest
FROM ${BASE_IMAGE}

# Docker may create missing parent directories for bind mounts as root; the post-create scripts then need to create /home/sa-user/workspace/build under that parent.
USER root
RUN mkdir -p /home/sa-user/workspace && chown sa-user:sa-user /home/sa-user/workspace

# Shared user setup and development tools are provided by the foundation images.
USER sa-user

# Optional: Set a label for the image
LABEL description="Dev Container"
