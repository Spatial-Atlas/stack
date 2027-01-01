# How to build Docker images

Run the build commands from the container scripts directory, relative to the repository root:

```shell
cd infrastructure/containers
```

## Container naming convention (In-progress )

| Channel | Type | Description | Naming convention |
|---|---|---|---|
| `foundation` | Internal | Base/build-stack images used to bootstrap builds (`os`, `base-devel`, `middleware-ros2`, etc.). | `ghcr.io/spatial-atlas/foundation/<flavor>-<device>:<tag>` |
| `devel` | Internal | Solution images for day-to-day development/testing. | `ghcr.io/spatial-atlas/devel/solution-<middleware>-<device>:<tag>` |
| `demo` | Internal | Demo-targeted snapshots for specific events/purposes. | `ghcr.io/spatial-atlas/demo/solution-<middleware>-<device>:demo-<yyyy-mm>-<motive>` |
| `release` | Release | Official internal release artifacts, versioned by release period. | `ghcr.io/spatial-atlas/release/solution-<middleware>-<device>:release-<yyyy-mm>` |
| `customer-<id>` | Customer | Customer-isolated delivery channel with scoped access controls. | `ghcr.io/spatial-atlas/customer-<id>/solution-<middleware>-<device>:release-<yyyy-mm>` |

## Development and production base images

A check mark indicates a dependency explicitly installed by the base Dockerfile.
The build type applies to libraries compiled from source. An explicit `--build-type` overrides both variant defaults for that invocation.

| Dependency | Development | Production |
|---|:---:|:---:|
| C++ toolchain | ✅ | ✅ |
| Rust toolchain (1.90.0) | ✅ | ✅ |
| GeographicLib, GTSAM, etc. | ✅ | ✅ |
| fmt (logging) | ✅ | ✅ |
| Core system dependencies | ✅ | ✅ |
| GDB, LLDB, Valgrind | ✅ | |
| CloudCompare | ✅ | |
| Google Benchmark | ✅ | |
| Python development tools | ✅ | |
| UV | ✅ | |
| fzf | ✅ | |
| Intel VTune (AMD64 only) | ✅ | |
| Build type | `RelWithDebInfo` | `Release` |

The Rust toolchain is shared and root-owned. Cargo uses each user’s `~/.cargo` for caches and installed binaries. The image puts `/home/sa-user/.cargo/bin` on `PATH` for all processes, so commands installed by `sa-user` with `cargo install` are available directly. Login shells also add the current user’s `~/.cargo/bin` to `PATH`; other users must configure it for non-login processes. Update the shared toolchain by rebuilding the image.

The image build script builds both `devel` and `production` targets from
[1-base.Dockerfile](../../infrastructure/containers/1-base.Dockerfile) and
[2.b-middleware-ros2.Dockerfile](../../infrastructure/containers/2.b-middleware-ros2.Dockerfile).
Each ROS 2 target inherits its matching base image. Only the development
targets copy and run the installation scripts for development tools and
`rosbags`. Both ROS 2 targets still include ROS Desktop, ros-dev-tools and colcon.

Rebuild and publish the foundation images before rebuilding devcontainers that use the registry images.

Note: The OS foundation creates `sa-user` with UID/GID 1000 to match the common first-user IDs on Linux hosts and preserve ownership of bind-mounted workspace files. Ubuntu 24.04 base images may already allocate those IDs to the default `ubuntu` account; leaving it in place would give `sa-user` different IDs and block remapping to host UID 1000, causing workspace write failures. See [devcontainers/images#1056](https://github.com/devcontainers/images/issues/1056). We remove that account when present, explicitly assign UID/GID 1000 to `sa-user`, and fail if another account still occupies either ID. Dev Containers continues to match the user to the host UID at startup for hosts with different IDs.

## Build

You can build both image types without exporting `CMAKE_TOOLCHAIN_FILE` on the host.

- Foundation Dockerfiles copy the toolchain from the monorepo to `/tmp/toolchain.cmake` and pass that path to the dependency build scripts.
- The solution Dockerfile uses the toolchain path selected by `sa workspace setup`.

### Foundation images

Run `sa host init` on the host, then open a new Bash terminal. The build script uses
`SPATIAL_ATLAS_DIR_PATH` to locate the monorepo for the Docker build context.
Run the commands below from this directory.

```bash
cd "$SPATIAL_ATLAS_DIR_PATH/stack/infrastructure/containers"
```

Supply the target device with `--target-device` or the `TARGET_DEVICE` environment variable. The flag takes precedence when both are set. Full builds currently support `amd64`; Jetson solution builds require CLI support for ROS Humble.

```bash
./build_docker_images.sh --target-device amd64
```

The builder derives Docker's platform and the Dockerfile build argument
`TARGET_HARDWARE` from that choice. Docker supplies `TARGETARCH` from the
platform. The Dockerfiles join the two values as `platform-${TARGETARCH}-${TARGET_HARDWARE}`
to select the appropriate stage.

| CLI device | Docker `--platform` | Dockerfile `TARGET_HARDWARE` | Selected stage |
|---|---|---|---|
| `amd64` | `linux/amd64` | `generic` | `platform-amd64-generic` |
| `jetson` | `linux/arm64` | `jetson` | `platform-arm64-jetson` |

Each invocation builds the five foundation images in this order: `os`, `base-devel`,
`middleware-ros2-devel`, `base-production`, and `middleware-ros2-production`. It then builds the solution image from the production ROS 2 foundation.
The OS image is shared. Each ROS 2 image uses its matching base. Local image
references follow `spatial-atlas/foundation/<flavor>-<device>:latest`.

By default, the development base compiles its native dependencies with
`RelWithDebInfo` and the production base uses `Release`. To compile both with debug settings, use the following command.

```bash
./build_docker_images.sh --target-device amd64 --build-type Debug
```

Images stay local by default. Add `--push` to publish each completed image to
GHCR before building the next one. Use `-h` or `--help` to print the options.

Direct Docker builds require the platform and `TARGET_HARDWARE` arguments shown above. Also pass `--target devel` or `--target production`
for the base and ROS 2 layers. Set `--build-arg BUILD_TYPE=RelWithDebInfo` or
`--build-arg BUILD_TYPE=Release` respectively for the base. For ROS 2, supply
`--build-arg BASE_IMAGE=spatial-atlas/foundation/base-<target>-<device>:latest`.

The Jetson build uses NVIDIA L4T. Generic ARM64 builds are currently unsupported.
The Compose services `workstation_deployment_jetson` and `robot_deployment_jetson` use Jetson solution images. The CLI currently requires ROS Jazzy, while the Jetson foundation uses Humble, so the full build is not yet supported for Jetson.

## Container Registry

### GitHub

#### Logging in

Generate a token following the instructions from https://oneuptime.com/blog/post/2026-02-08-how-to-push-docker-images-to-github-container-registry/view

**Note: copy and save your token in a safe place, you won't see it again!**

Log into the container registry at `ghcr.io` and input your personal token when prompted for your password:

```shell
docker login ghcr.io -u <user_name>
```

You can inspect our images at https://github.com/orgs/spatial-atlas/packages

#### Pushing images

##### Foundation

With `--push`, each successful build is tagged and pushed before the next build starts. A build or push failure stops the sequence. Images already pushed remain available.

###### amd64

```shell
./build_docker_images.sh --target-device amd64 --push
```


#### Using images for GitHub Actions

If you want your images to be accessible for Actions, click on them in

https://github.com/orgs/spatial-atlas/packages

and then:
1. Link the image to the repository as explained [here](https://docs.github.com/en/packages/learn-github-packages/connecting-a-repository-to-a-package)
2. Give GitHub Actions of the repository access to the image as explained [here](https://docs.github.com/en/packages/learn-github-packages/configuring-a-packages-access-control-and-visibility#ensuring-workflow-access-to-your-package)


## Solution images

For amd64, the script builds solution images after the foundation images.

The production foundation produces `spatial-atlas/release/solution-ros2-amd64:latest`. Add `--push` to publish it under `ghcr.io`. Docker builds from the current checkout, including local changes; it does not clone a Git ref or produce a revision tag.

The solution Dockerfile installs ROS dependencies in a shared stage, installs `sa` from this checkout, and runs `sa workspace setup all` and `sa workspace build all`. The final stage copies the core and ROS 2 install trees without the build trees or source checkout. Package selection and ROS exclusions come from `workspace.toml`. The CLI uses `RelWithDebInfo` and four threads for the core build; ROS options come from the colcon defaults template. `--build-type` applies only to foundation images.

The Jetson foundation uses ROS Humble, but the current CLI sources ROS Jazzy. The script therefore fails early for Jetson.
