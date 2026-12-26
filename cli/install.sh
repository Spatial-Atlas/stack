#!/bin/sh
set -eu

repository=https://github.com/Spatial-Atlas/stack

fail() {
    printf 'Error: %s\n' "$1" >&2
    exit 1
}

identify_target() {
    # Determine the target platform based on the system's architecture.
    case "$(uname -s):$(uname -m)" in
        Linux:x86_64) target=x86_64-unknown-linux-gnu ;;
        Linux:aarch64|Linux:arm64) target=aarch64-unknown-linux-gnu ;;
        *) fail 'Unsupported platform: sa binaries are available for Linux x86-64 and ARM64.' ;;
    esac
    printf 'Detected platform: %s\n' "$target"
}

download_release() {
    archive="sa-${target}.tar.gz"

    # Download the release archive and its checksum for the selected target.
    printf 'Downloading %s...\n' "$archive"
    curl -fsSL "$repository/releases/latest/download/$archive" -o "$tmp_dir/$archive" \
        || fail "Cannot download $archive."
    curl -fsSL "$repository/releases/latest/download/$archive.sha256" -o "$tmp_dir/$archive.sha256" \
        || fail "Cannot download the checksum for $archive."
    
    # Verify the downloaded archive against its checksum.
    printf 'Verifying checksum...\n'
    (cd "$tmp_dir" && sha256sum -c "$archive.sha256") \
        || fail 'Checksum verification failed.'
}

install_release() {
    printf 'Installing sa...\n'

    # Extract the binary
    tar -xzf "$tmp_dir/$archive" -C "$tmp_dir" sa || fail 'Cannot extract the sa binary.'
    install_dir="$HOME/.local/bin"
    mkdir -p "$install_dir" || fail "Cannot create $install_dir."

    # Copy the extracted binary to the installation directory.
    install -m 755 "$tmp_dir/sa" "$install_dir/sa" || fail "Cannot install sa to $install_dir."
    printf 'Success: installed sa to %s/sa\n' "$install_dir"

    # Check if the installation directory is in the PATH.
    case ":$PATH:" in
        *":$install_dir:"*) ;;
        *) printf 'Add %s to PATH before running sa.\n' "$install_dir" ;;
    esac
}

# Identify the target platform
identify_target

# Create a temporary directory for downloading the release.
tmp_dir=$(mktemp -d) || fail 'Cannot create a temporary directory.'
trap 'rm -rf "$tmp_dir"' EXIT
trap 'exit 1' HUP INT TERM

# Download the release for the identified target.
download_release

# Install the downloaded release
install_release
