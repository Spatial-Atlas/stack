# Software Stack

Start with the [stack quickstart](quickstart.md) to install the CLI and initialize the workspace. Use `sa container dev` for the [development container](containers/devcontainer.md). To run prebuilt solution images, use the Docker Compose workflow below.

## Solution container presets

The shared [Docker Compose file](../infrastructure/containers/spatial_atlas.compose.yaml) defines workstation and robot services. Images are distributed through GitHub Container Registry (`ghcr.io`).

| Service | Target | Usage |
| --- | --- | --- |
| `workstation_deployment_amd64` | x86-64 | Dataset playback and simulation, with dataset and X11 mounts. |
| `workstation_deployment_jetson` | NVIDIA Jetson | Dataset playback and simulation, with dataset and X11 mounts. |
| `robot_deployment_amd64` | x86-64 | On-robot deployment. |
| `robot_deployment_jetson` | NVIDIA Jetson | On-robot deployment. |

The Jetson presets target Jetson hardware, rather than generic ARM64 hosts. GPU runtime options in the Compose file are commented out; enable them if your deployment needs NVIDIA GPU access.

## Start a solution container

Run these commands in a **Bash terminal on the host**, after `sa init`. Stop the development container with `sa container dev stop` first if it is running, to avoid running both environments on the shared host network.

```sh
source ~/.bashrc
cd "$SPATIAL_ATLAS_DIR_PATH/stack"
export COMPOSE_FILE="$PWD/infrastructure/containers/spatial_atlas.compose.yaml"
export SA_SERVICE=workstation_deployment_amd64

docker compose pull "$SA_SERVICE"
docker compose up -d "$SA_SERVICE"
docker compose exec "$SA_SERVICE" bash
```

Choose `SA_SERVICE` from the table above for your hardware and deployment. Run the exports in each host terminal where you use Compose. If pulling reports an authorization error, use `docker login ghcr.io` with credentials authorized for the image, then retry.

The workspace variable `SPATIAL_ATLAS_DIR_PATH` is required by the Compose file. Workstation services mount `$SPATIAL_ATLAS_DIR_PATH/datasets` at `/home/sa-user/workspace/datasets`; put datasets in the host directory and use the container path when launching applications.

The container stays running for interactive use; starting it does not launch Wayfinder. Continue with the [Wayfinder SLAM quickstart](solutions/wayfinder_slam/quickstart.md#2-run-wayfinder) to launch the application.

### Open another shell

From a host terminal with the Compose variables above set:

```sh
docker compose exec "$SA_SERVICE" bash
```

### Stop the container

Exit the container shell, then run on the host:

```sh
docker compose stop "$SA_SERVICE"
```

### User credentials

The default user within the solution containers is `sa-user`, and the password is `spatialatlas`.

## Build directories inside container

Inside the container workspace (`/home/sa-user/workspace`), build artifacts are split by stack layer:

- `build/plain_ws`:
  - Builds core C++ libraries (non-ROS packages, for example `systems/slam`, `libraries/*`).
  - Typical folders: `build/plain_ws/build`, `build/plain_ws/install`, `build/plain_ws/log`.

- `build/ros2_ws`:
  - Builds ROS2 packages (for example `slam_ros2`, `slam_ros2_msgs`, `wayfinder_api`).
  - Typical folders: `build/ros2_ws/build`, `build/ros2_ws/install`, `build/ros2_ws/log`.

Why this split:

- Faster incremental builds by isolating stable core libraries from ROS2 overlays.
- Cleaner dependency layering (`ros2_ws` consumes artifacts from `plain_ws`).
- Easier CI/runtime diagnosis when one layer fails.

Practical reminders:

- Source `plain_ws/install` before building/running `ros2_ws` when required by your shell workflow.
- When switching branches with ABI-impacting changes, clean both layers if linker/runtime mismatches appear.
