#!/bin/bash

SCRIPTS_DIR="${HOME}/workspace/source/.devcontainer/scripts"

# Build workspaces.
sh "${SCRIPTS_DIR}/post_create/set_up_plain_ws.sh"

if [ "$MIDDLEWARE" = "ROS1" ]; then
    sh "${SCRIPTS_DIR}/post_create/set_up_ros1_ws.sh"
elif [ "$MIDDLEWARE" = "ROS2" ]; then
    sh "${SCRIPTS_DIR}/post_create/set_up_ros2_ws.sh"
else
    echo "Error: MIDDLEWARE environment variable must be set to either 'ROS1' or 'ROS2'."
    exit 1
fi

# Tooling
## Add Intel VTune environment setup to .bashrc if not already present
VTUNE_VARS_LINE="source /opt/intel/oneapi/vtune/latest/vtune-vars.sh"
if ! grep -Fxq "$VTUNE_VARS_LINE" "${HOME}/.bashrc"; then
    echo "$VTUNE_VARS_LINE" >> "${HOME}/.bashrc"
fi

## Add Loki-shell environment setup to .bashrc if not already present
FZF_VARS_LINE="source /home/${USER}/.fzf.bash"
if ! grep -Fxq "$FZF_VARS_LINE" "${HOME}/.bashrc"; then
    echo "$FZF_VARS_LINE" >> "${HOME}/.bashrc"
fi
LOKI_SHELL_URL_LINE="export LOKI_URL=\"http://localhost:4100\""
if ! grep -Fxq "$LOKI_SHELL_URL_LINE" "${HOME}/.bashrc"; then
    echo "$LOKI_SHELL_URL_LINE" >> "${HOME}/.bashrc"
fi
LOKI_SHELL_VARS_LINE="source /home/${USER}/.loki-shell/shell/loki-shell.bash"
if ! grep -Fxq "$LOKI_SHELL_VARS_LINE" "${HOME}/.bashrc"; then
    echo "$LOKI_SHELL_VARS_LINE" >> "${HOME}/.bashrc"
fi