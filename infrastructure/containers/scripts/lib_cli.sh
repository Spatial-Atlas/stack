# Shared CLI for the two foundation and solution image build entry points.
print_usage() {
  cat <<EOF_HELP
Usage: ${0##*/} --target-device <amd64|jetson> [--build-type TYPE] [--push]
  --target-device DEVICE   Required unless TARGET_DEVICE is set.
  --build-type TYPE        Override the default CMake build type.
  --push                   Publish the built images to GHCR.
  -h, --help               Show this help and exit.

Foundation builds use SPATIAL_ATLAS_DIR_PATH and run from infrastructure/containers.
Foundation stages: amd64 selects platform-amd64-generic and jetson selects platform-arm64-jetson.
Foundation builds use RelWithDebInfo (devel) and Release (production) unless --build-type overrides both.
With --push, each foundation image is published before the next build starts.
Solution default: BUILD_TYPE, or Release when unset.
EOF_HELP
}

# Store the device, build type, and push flag in the caller’s argument array.
parse_command_arguments() {
  local -n parsed_arguments="$1"
  shift
  local device="${TARGET_DEVICE:-}" build_type="" push=false
  while (( $# )); do
    case "$1" in
      --target-device|--build-type)
        if [[ -z "${2:-}" || "$2" == -* ]]; then
          echo "Missing value for $1" >&2
          return 1
        fi
        if [[ "$1" == --target-device ]]; then
          device="$2"
        else
          build_type="$2"
        fi
        shift 2 ;;
      --push) push=true; shift ;;
      -h|--help) print_usage; exit 0 ;;
      *) print_usage >&2; return 1 ;;
    esac
  done

  parsed_arguments=("$device" "$build_type" "$push")
}

# Resolve the Docker platform for a supported device.
resolve_docker_platform() {
  case "$1" in
    amd64) echo linux/amd64 ;;
    jetson) echo linux/arm64 ;;
    *) echo "Set --target-device or TARGET_DEVICE to amd64 or jetson." >&2; return 1 ;;
  esac
}
