ARG BASE_IMAGE=ghcr.io/spatial-atlas/foundation/middleware-ros2-devel-amd64:latest
FROM ${BASE_IMAGE}

# Prepare the workspace as the container user before Docker mounts the source.
# TODO revise why this explicit step is necessary
USER sa-user
RUN mkdir -p /home/sa-user/workspace

# Optional: Set a label for the image
LABEL description="Dev Container"
