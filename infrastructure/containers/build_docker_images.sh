#!/usr/bin/env bash

set -euo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/scripts/lib_cli.sh"

# Build one image and optionally publish its device-specific tag.
build_image() {
  local image_flavor="$1"
  local dockerfile_relpath="$2"
  local target_device="$3"
  local docker_build_context="$4"
  local push_enabled="$5"
  local image_namespace="$6"
  # Forward the remaining arguments to Docker, including stage-specific build flags.
  shift 6

  # Determine the Docker-specific platform and target hardware for the build.
  # Each Dockerfile joins TARGETARCH and TARGET_HARDWARE to select its stage.
  local docker_platform
  docker_platform="$(resolve_docker_platform "$target_device")"
  local docker_build_arg_target_hardware
  case "$target_device" in
    amd64) docker_build_arg_target_hardware=generic ;; # platform-amd64-generic
    jetson) docker_build_arg_target_hardware=jetson ;;  # platform-arm64-jetson
  esac

  local local_docker_image_ref="spatial-atlas/${image_namespace}/${image_flavor}-${target_device}:latest"
  docker image build --platform "$docker_platform" --build-arg "TARGET_HARDWARE=${docker_build_arg_target_hardware}" \
    "$@" -t "$local_docker_image_ref" -f "$dockerfile_relpath" "$docker_build_context"

  if [[ "$push_enabled" == true ]]; then
    local ghcr_docker_image_ref="ghcr.io/${local_docker_image_ref}"
    docker tag "$local_docker_image_ref" "$ghcr_docker_image_ref"
    docker push "$ghcr_docker_image_ref"
  fi
}

# Resolve the build settings and build each image after its parent is available.
build_foundation_images() {
  local target_device="$1"
  local build_type_override="$2"
  local push_enabled="$3"
  local docker_build_context="${SPATIAL_ATLAS_DIR_PATH:?Set SPATIAL_ATLAS_DIR_PATH to the workspace containing the stack.}/stack"
  # These arguments belong to build_image. Docker flags follow them at each call site.
  local common_builder_arguments=("$target_device" "$docker_build_context" "$push_enabled" foundation)

  # Build the OS image first, as it serves as the base for subsequent images.
  build_image "os" "0-os.Dockerfile" "${common_builder_arguments[@]}"

  # Each ROS 2 variant uses the matching base image built in the same iteration.
  local docker_target_stage build_type
  for docker_target_stage in devel production; do
    case "$docker_target_stage" in
      devel) build_type=RelWithDebInfo ;;
      production) build_type=Release ;;
    esac

    build_image "base-${docker_target_stage}" "1-base.Dockerfile" "${common_builder_arguments[@]}" \
      --target "$docker_target_stage" --build-arg "BUILD_TYPE=${build_type_override:-$build_type}"
    build_image "middleware-ros2-${docker_target_stage}" "2.b-middleware-ros2.Dockerfile" "${common_builder_arguments[@]}" \
      --target "$docker_target_stage" \
      --build-arg "BASE_IMAGE=spatial-atlas/foundation/base-${docker_target_stage}-${target_device}:latest"
  done
}

build_solution_images() {
  local target_device="$1"
  local push_enabled="$2"
  local docker_build_context="${SPATIAL_ATLAS_DIR_PATH:?Set SPATIAL_ATLAS_DIR_PATH to the workspace containing the stack.}/stack"
  build_image "solution-ros2" "3-solution-ros2.Dockerfile" "$target_device" "$docker_build_context" "$push_enabled" release \
    --build-arg "BASE_IMAGE=spatial-atlas/foundation/middleware-ros2-production-${target_device}:latest"
}

parsed_cli_arguments=()
parse_command_arguments parsed_cli_arguments "$@"
target_device="${parsed_cli_arguments[0]}"
build_type="${parsed_cli_arguments[1]}"
push_enabled="${parsed_cli_arguments[2]}"

resolve_docker_platform "$target_device" >/dev/null
if [[ "$target_device" == jetson ]]; then
  echo "Solution builds require ROS Jazzy, but the Jetson foundation uses Humble." >&2
  exit 1
fi

build_foundation_images "$target_device" "$build_type" "$push_enabled"
build_solution_images "$target_device" "$push_enabled"
