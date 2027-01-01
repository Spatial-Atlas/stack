#!/bin/sh
set -eu

# Install the CLI from this checkout, then prepare the development workspaces.
cargo install --locked --force --path "${HOME}/workspace/source/cli"
"${CARGO_HOME:-${HOME}/.cargo}/bin/sa" workspace setup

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
