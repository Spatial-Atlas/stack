ARG BASE_IMAGE=ghcr.io/spatial-atlas/foundation/middleware-ros2-devel-amd64:latest
FROM ${BASE_IMAGE}

# Shared user setup and development tools are provided by the foundation images.
USER sa-user

# Optional: Set a label for the image
LABEL description="Dev Container"
