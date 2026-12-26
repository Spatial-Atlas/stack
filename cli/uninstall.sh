#!/bin/sh
set -eu

setup_colors() {
    success_color='' stdout_reset='' error_color='' stderr_reset=''
    if [ -t 1 ]; then
        success_color=$(printf '\033[32m')
        stdout_reset=$(printf '\033[0m')
    fi
    if [ -t 2 ]; then
        error_color=$(printf '\033[31m')
        stderr_reset=$(printf '\033[0m')
    fi
}

fail() {
    printf '\n%sError: %s%s\n' "$error_color" "$1" "$stderr_reset" >&2
    exit 1
}

uninstall_cli() {
    binary="$HOME/.local/bin/sa"
    printf '[1/1] Removing Spatial Atlas CLI...\n'
    if [ ! -e "$binary" ] && [ ! -L "$binary" ]; then
        printf '\nSpatial Atlas CLI is not installed at %s.\n' "$binary"
        return
    fi
    rm "$binary" || fail "Cannot remove $binary."
    printf '\n%sSpatial Atlas CLI uninstalled: %s%s\n' "$success_color" "$binary" "$stdout_reset"
}

setup_colors
uninstall_cli
printf '\nWorkspace files and shell settings have been left in place.\n'
