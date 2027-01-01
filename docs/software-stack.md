# Software Stack

## Containers

The Spatial Atlas stack is containerized. Images are distributed through the GitHub Container Registry (`ghcr.io`).

The hierarchy of containers is shown in the picture below:

![Spatial Atlas container hierarchy](pictures/container-hierarchy.png)

There is an 'OS' layer that's built at the start. Then, we extend it by adding middleware-agnostic libraries and tools in a 'base' layer. Last, we finalize by integrating middleware (ROS1/ROS2).

### Development container

The [development container](containers/devcontainer.md) is made for writing software. Its [Compose configuration](../.devcontainer/devcontainer.compose.yaml) mounts the repository; the Dev Container configuration provides editor integration, tools, and workspace setup when created.

Docker names the development container `dev_container`. The development container can be managed with `sa container dev` (see [development container commands](cli/README.md#manage-the-development-container)).

### Runtime containers

Runtime containers provide environments for running the Spatial Atlas stack. They support multiple presets, which are defined in the [runtime Compose file](../infrastructure/containers/runtime.compose.yaml).


| Preset | Docker container name | Target | Usage |
| --- | --- | --- | --- |
| `workstation_deployment_amd64` | `spatial-atlas-workstation-deployment-amd64` | x86-64 | Dataset playback and simulation, with dataset and X11 mounts. |
| `workstation_deployment_jetson` | `spatial-atlas-workstation-deployment-jetson` | NVIDIA Jetson | Dataset playback and simulation, with dataset and X11 mounts. |
| `robot_deployment_amd64` | `spatial-atlas-robot-deployment-amd64` | x86-64 | On-robot deployment. |
| `robot_deployment_jetson` | `spatial-atlas-robot-deployment-jetson` | NVIDIA Jetson | On-robot deployment. |

The Jetson presets target Jetson hardware, rather than generic ARM64 hosts. GPU runtime options in the Compose file are commented out; enable them if your deployment needs NVIDIA GPU access.

The runtime containers can be managed with `sa container runtime` (see [runtime container commands](cli/README.md#manage-a-runtime-container)).

### Build directories inside containers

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
