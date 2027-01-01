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

repository=https://github.com/Spatial-Atlas/stack

fail() {
    printf '\n%sError: %s%s\n' "$error_color" "$1" "$stderr_reset" >&2
    exit 1
}

identify_target() {
    # Determine the target platform based on the system's architecture.
    case "$(uname -s):$(uname -m)" in
        Linux:x86_64) target=x86_64-unknown-linux-gnu ;;
        Linux:aarch64|Linux:arm64) target=aarch64-unknown-linux-gnu ;;
        *) fail 'Unsupported platform: sa binaries are available for Linux x86-64 and ARM64.' ;;
    esac
    printf '[1/3] Platform: %s\n' "$target"
}

download_release() {
    archive="sa-${target}.tar.gz"

    # Download the release archive and its checksum for the selected target.
    printf '[2/3] Downloading the latest release...\n'
    curl -fsSL "$repository/releases/latest/download/$archive" -o "$tmp_dir/$archive" \
        || fail "Cannot download $archive."
    curl -fsSL "$repository/releases/latest/download/$archive.sha256" -o "$tmp_dir/$archive.sha256" \
        || fail "Cannot download the checksum for $archive."
    
    # Verify the downloaded archive against its checksum.
    (cd "$tmp_dir" && sha256sum --status -c "$archive.sha256") \
        || fail 'Checksum verification failed.'
}

warn_duplicate_installations() (
    # Cargo's installation can remain even when its bin directory is off PATH.
    cargo_bin="${CARGO_HOME:-$HOME/.cargo}/bin"
    remaining_path=$PATH
    case ":$remaining_path:" in
        *":$cargo_bin:"*) ;;
        *) remaining_path="$remaining_path:$cargo_bin" ;;
    esac

    # Iterate through each directory in the PATH to find potential conflicting installations.
    excluded_binary=${1:-}
    seen_paths=':'
    found_installation=false
    while :; do
        path_dir=${remaining_path%%:*}
        candidate=${path_dir:-.}/sa
        case "$seen_paths" in
            *":$candidate:"*) ;;
            *)
                seen_paths="$seen_paths$candidate:"
                if [ -f "$candidate" ] && [ -x "$candidate" ] && [ "$candidate" != "$excluded_binary" ]; then
                    printf '\nWarning: another sa installation found at %s.\n' "$candidate" >&2
                    found_installation=true
                fi
                ;;
        esac
        case "$remaining_path" in
            *:*) remaining_path=${remaining_path#*:} ;;
            *) break ;;
        esac
    done

    # Warn the user if any other installations were found.
    if [ -n "$excluded_binary" ]; then
        active_sa=$(command -v sa) || active_sa=''
        if [ -n "$active_sa" ] && [ "$active_sa" != "$excluded_binary" ]; then
            printf '\nWarning: sa currently resolves to %s instead of %s.\n' "$active_sa" "$excluded_binary" >&2
            printf 'Put %s first in PATH or remove the unwanted installation.\n' "${excluded_binary%/*}" >&2
        fi
    fi

    # Provide guidance for removing conflicting installations if any were found.
    if [ "$found_installation" = true ]; then
        printf 'For a Cargo-managed installation, run: cargo uninstall sa\n' >&2
        printf 'Other installations must be removed using their original installation method.\n' >&2
    fi
)

install_release() {
    printf '[3/3] Checksum verified. Installing sa...\n'

    # Extract the binary
    tar -xzf "$tmp_dir/$archive" -C "$tmp_dir" sa || fail 'Cannot extract the sa binary.'
    install_dir="$HOME/.local/bin"
    mkdir -p "$install_dir" || fail "Cannot create $install_dir."

    # Copy the extracted binary to the installation directory.
    install -m 755 "$tmp_dir/sa" "$install_dir/sa" || fail "Cannot install sa to $install_dir."
    printf '\n%sSpatial Atlas CLI installed: %s/sa%s\n' "$success_color" "$install_dir" "$stdout_reset"

    # Check if the installation directory is in the PATH.
    case ":$PATH:" in
        *":$install_dir:"*) ;;
        *) printf '\nAdd sa to your PATH for this shell:\n  export PATH="$HOME/.local/bin:$PATH"\n' ;;
    esac
    warn_duplicate_installations "$install_dir/sa"
    printf '\nNext: run '\''sa host init'\'' to set up your workspace.\n'
}

install_cli() (
    identify_target

    tmp_dir=$(mktemp -d) || fail 'Cannot create a temporary directory.'
    trap 'rm -rf "$tmp_dir"' EXIT
    trap 'exit 1' HUP INT TERM

    download_release
    install_release
)

uninstall_cli() {
    binary="$HOME/.local/bin/sa"
    printf '[1/1] Removing Spatial Atlas CLI...\n'
    if [ ! -e "$binary" ] && [ ! -L "$binary" ]; then
        printf '\nSpatial Atlas CLI is not installed at %s.\n' "$binary"
    else
        rm "$binary" || fail "Cannot remove $binary."
        printf '\n%sSpatial Atlas CLI uninstalled: %s%s\n' "$success_color" "$binary" "$stdout_reset"
    fi
    warn_duplicate_installations
    printf '\nWorkspace files and shell settings have been left in place.\n'
}

print_help() {
    cat <<'HELP'
Install or uninstall the Spatial Atlas CLI.

Usage: sh install.sh [OPTION]

With no option, download and install the latest release to ~/.local/bin/sa.

Options:
  --uninstall  Remove ~/.local/bin/sa and warn about remaining installations.
  -h, --help   Show this help and exit.

Uninstallation preserves workspace files, shell settings, and Cargo installations.
Remove a Cargo-managed installation with: cargo uninstall sa
HELP
}

setup_colors
case "$#:$*" in
    0:) install_cli ;;
    1:--uninstall) uninstall_cli ;;
    1:--help|1:-h) print_help ;;
    *) fail 'Invalid arguments. Run with --help or -h for available options.' ;;
esac
