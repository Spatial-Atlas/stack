# Software Stack

Our software stack is containerized and distributed through Docker images.

## Presets

Our stack can be run based on different presets, that we declare in the file `spatial_atlas.compose.yaml`:

| Preset | Description | Required parameters |
|---|---|---|
| `workstation_deployment_arm64` | x86 container for dataset and simulation-based deployment. | Env. var `DATASETS_PATH` |
| `workstation_deployment_x86` | arm64 container for dataset and simulation-based deployment. | Env. var `DATASETS_PATH` |
| `robot_deployment_arm64` | arm64 container for on-robot deployment. | |
| `robot_deployment_x86` | x86 container for on-robot deployment. | |

## Access containers

We distribute solution images through GitHub Container Registry (`ghcr.io`).

1. Create a GitHub Personal Access Token (classic) with `read:packages` permission.
2. Log in to the registry:

```shell
docker login ghcr.io -u <user_name>
```

### User credentials

The default user within the containers is `sa-user`, and the password is `spatialatlas`.

### Start containers

```shell
docker compose -f spatial_atlas.compose.yaml up -d <preset>
```

### Accessing an active container shell

To enter the shell of an active container, run the following command in a terminal:

```shell
docker compose -f spatial_atlas.compose.yaml exec <preset> bash
```

### Stop containers

```shell
docker compose -f spatial_atlas.compose.yaml stop <preset>
```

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
