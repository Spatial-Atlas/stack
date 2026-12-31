# Quickstart

## Step 1 - Accessing our software containers

We distribute our solution in Docker images, through the GitHub Container Registry (`ghcr.io`).

Verify you are logged in by running:

```shell
docker manifest inspect ghcr.io/spatial-atlas/solution-ros2-x86:latest
```

<details>
<summary>Expected output</b></summary>
```xml
{
	"schemaVersion": 2,
	"mediaType": "application/vnd.docker.distribution.manifest.v2+json",
	"config": {
		"mediaType": "application/vnd.docker.container.image.v1+json",
		"size": 41862,
		"digest": "sha256:c79dcb4d4de126ce7c0a4f8a334c95d867eb1a959bd496d9dd13c7ee72c0f1b4"
	},
    ...
}
```
</details>

## Step 2 - Running our containers

### Working with datasets

1. **Mounting datasets into the container**

If you intend to run the containers with a `workbench` preset, you need to export the environment variable `DATASETS_PATH` in your shell (temporary), or add it to the `~/.bashrc` file (persistent) of your host machine user.

`DATASETS_PATH` should point to a directory where you store datasets for your tests. This directory will be mounted within the containers.

2. **Figuring out absolute paths within datasets**

We recommend using the command `realpath`, which is available by default in our containers:

```shell
realpath <relative_path>
```

<details>
<summary><b>Preset: Workbench deployment (arm64)</b></summary>
Start container:

```shell
docker compose -f spatial_atlas.compose.yaml up -d workstation_deployment_arm64
```

Accessing an active container:
```shell
docker compose -f spatial_atlas.compose.yaml exec workstation_deployment_arm64 bash
```

Stop container:
```shell
docker compose -f spatial_atlas.compose.yaml stop workstation_deployment_arm64
```
</details>

<details>
<summary><b>Preset: Workbench deployment (x86)</b></summary>
### Preset: Workbench deployment (x86)

Start container:

```shell
docker compose -f spatial_atlas.compose.yaml up -d workstation_deployment_x86
```

Accessing an active container:
```shell
docker compose -f spatial_atlas.compose.yaml exec workstation_deployment_x86 bash
```

Stop container:
```shell
docker compose -f spatial_atlas.compose.yaml stop workstation_deployment_x86
```
</details>

<details>
<summary><b>Preset: Robot deployment (arm64)</b></summary>
Start container:

```shell
docker compose -f spatial_atlas.compose.yaml up -d robot_deployment_arm64
```

Accessing an active container:
```shell
docker compose -f spatial_atlas.compose.yaml exec robot_deployment_arm64 bash
```

Stop container:
```shell
docker compose -f spatial_atlas.compose.yaml stop robot_deployment_arm64
```
</details>

<details>
<summary><b>Preset: Robot deployment (x86)</b></summary>

Start container:

```shell
docker compose -f spatial_atlas.compose.yaml up -d robot_deployment_x86
```

Accessing an active container:
```shell
docker compose -f spatial_atlas.compose.yaml exec robot_deployment_x86 bash
```

Stop container:
```shell
docker compose -f spatial_atlas.compose.yaml stop robot_deployment_x86
```
</details>

## Step 3 - Running Wayfinder

### Starting the Zenoh router

The current iteration of Wayfinder relies on ROS2 and RMW Zenoh to run.

In a new terminal, access the container, and run:

```shell
ros2 run rmw_zenoh_cpp rmw_zenohd
```

### Workbench deployment

#### Sequential mode + datasets

```shell
ros2 launch wayfinder_<customer-name> workbench_sequential.xml \
  dataset_path:=<path_to_mcap_dataset>
```

#### Standalone mode + datasets

In a container shell, run:

```shell
ros2 launch wayfinder_<customer-name> workbench_standalone.xml
```

Then, in another container shell, run:

```shell
ros2 bag play --clock 100 -p <path_to_mcap>
```

Note: if the `mcap` contains topics like `/tf`, or `/tf_static`, they should be excluded. We recommend adding the flag `--topics <topic_A> <topic_B` (ROS2 Humble) to whitelist the topics to play, or `--exclude-topics /tf /tf_static` to blacklist undesired topics (from ROS2 Jazzy).

#### Standalone mode + simulation

Before running the system, start your simulation environment.

Then, run:

```shell
ros2 launch wayfinder_<customer-name> workbench_standalone.xml
```

### Robot deployment

Launch the system on the robot:

```shell
ros2 launch wayfinder_<customer-name> robot.xml
```

## Step 4 - Visualizing results

### RViz

The RViz dashboard provides a 3D view of the active SLAM outputs, including trajectory, map point cloud, and estimated rigid-body transformations.

![RViz Spatial Atlas Dashboard](./pictures/RViz-SpatialAtlas-Dashboard.png)

RViz file:
- `Foxglove-SpatialAtlas-Dashboard.rviz`

### Foxglove

Run the Foxglove Bridge within a container with:

```shell
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```


The Foxglove dashboard provides a synchronized operational view for runtime monitoring of trajectory, transforms, and map.

![Foxglove Spatial Atlas Dashboard](./pictures/Foxglove-SpatialAtlas-Dashboard.png)


Foxglove file:
- `RViz-SpatialAtlas-Dashboard.rviz`

## Importing geo-referenced maps from PLY

Wayfinder can import dense prior maps from PLY by converting them to the internal map format (`.tmap`) with geodetic metadata.

Recommended path:

- Use `wayfinder_api` example `example_convert_map_file`.
- Provide at least:
  - input PLY path
  - output `.tmap` path
  - one offset source (`--compute-offset` or `--offset-file`)
  - `--utm-zone` to embed geodetic metadata.

Important:

- `T_enu_map` semantics must be consistent with your mapping convention.
- Wrong sign/scale on vertical offset can produce large map-frame Z errors during relocalization.
- If `--utm-zone` is omitted, map conversion succeeds but no geodetic anchor is embedded, and geodetic-anchor consumers will report it as unavailable.
