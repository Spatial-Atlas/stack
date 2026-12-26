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
    printf '\nNext: run sa init to set up your workspace.\n'
}

# Identify the target platform
setup_colors
identify_target

# Create a temporary directory for downloading the release.
tmp_dir=$(mktemp -d) || fail 'Cannot create a temporary directory.'
trap 'rm -rf "$tmp_dir"' EXIT
trap 'exit 1' HUP INT TERM

# Download the release for the identified target.
download_release

# Install the downloaded release
install_release
