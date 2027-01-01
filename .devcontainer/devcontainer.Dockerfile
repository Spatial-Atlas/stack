ARG BASE_IMAGE=ghcr.io/spatial-atlas/foundation/middleware-ros2-devel-amd64:latest
FROM ${BASE_IMAGE}

# Create the workspace as sa-user so it can write build outputs alongside the
# source and datasets mounts. Docker may otherwise create the parent as root.
USER sa-user
RUN mkdir -p /home/sa-user/workspace

# Optional: Set a label for the image
LABEL description="Dev Container"
