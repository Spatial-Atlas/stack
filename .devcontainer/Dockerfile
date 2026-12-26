ARG BASE_IMAGE=ghcr.io/spatial-atlas/foundation/middleware-ros2-devel-amd64:latest
FROM ${BASE_IMAGE}

USER root

# Specific to ubuntu 24.04 containers -> delete default ubuntu user to avoid conflicts
# Reference: https://github.com/devcontainers/images/issues/1056
RUN userdel -r ubuntu \
    && groupmod --gid 1000 sa-user \
    && usermod --uid 1000 --gid 1000 sa-user \
    && chown -R sa-user:sa-user /home/sa-user

USER sa-user

# Install fzf (fuzzy finder) for command-line searching
RUN git clone --depth 1 https://github.com/junegunn/fzf.git "$HOME/.fzf" \
    && "$HOME/.fzf/install" --all --no-update-rc

# Optional: Set a label for the image
LABEL description="Dev Container"
