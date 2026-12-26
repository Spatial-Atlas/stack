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

If you intend to run the containers with a `workbench` preset, you need to add export the environment variable `DATASETS_PATH` in your shell (temporary), or add it to the `~/.bashrc` file (persistent) of your host machine user.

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

## Quick examples

### Dataset evaluation - HILTI SLAM Challenge

Download the `exp06_construction_upper_level_3` dataset from:

- https://drive.google.com/drive/folders/1KSUFzNsjTC6NLbiQMoGLhC1iXSs1ZyPp?usp=drive_link

and configure the Docker Compose file to point to the folder where the dataset is stored.

#### Offline mode

Enter a container shell and run:

```shell
# example path, adjust to your actual downloaded file/folder
DATASET_PATH=/home/sa-user/workspace/datasets/exp06_construction_upper_level_3

ros2 launch slam_ros2 workbench_sequential.xml \
  sensor_configuration:=hilti_slam_challenge_2022 \
  dataset_path:=${DATASET_PATH}
```

<details>
<summary>Expected output</summary>

Expected visualization:

![exp06 motion](./pictures/exp06-motion.gif)

The following conditions are also satisfied:

- `ros2 topic hz /slam/trajectory/T_map_robot` shows a rate close to 10Hz
- `ros2 topic hz /trajectory_fuser/trajectory/T_enu_robot` is not published
- `ros2 topic hz /dense_mapper/map_point_cloud` shows a rate close to 0.5Hz
- `/tf` and `/tf_static` are available

The terminal where the node was launched shows:

```shell
[INFO] [launch]: All log files can be found below /home/ynava/.ros/log/2026-04-10-18-19-40-662496-ynava-ThinkPad-P1-Gen-5-50903
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [sequential_replayer_node-1]: process started with pid [50906]
[INFO] [transform_broadcaster_node-2]: process started with pid [50907]
[INFO] [dense_mapping_node-3]: process started with pid [50908]
[INFO] [rviz2-4]: process started with pid [50909]
[rviz2-4] QStandardPaths: XDG_RUNTIME_DIR not set, defaulting to '/tmp/runtime-ynava'
[transform_broadcaster_node-2] [INFO] [1775837980.830006801] [transform_broadcaster]: Using YAML backend for static coordinate frame transforms.
[transform_broadcaster_node-2] [INFO] [1775837980.831709479] [transform_broadcaster]: Broadcasted static transforms T_base_lidar, T_base_gnss1, T_base_gnss2 and T_base_imu when available.
[transform_broadcaster_node-2] [INFO] [1775837980.831745511] [transform_broadcaster]: Skipping T_enu_origin publication: enuFrameId is not configured.
[dense_mapping_node-3] [INFO] [1775837980.841574161] [dense_mapper]: Using YAML backend for static coordinate frame transforms.
[dense_mapping_node-3] [INFO] [1775837980.842755488] [dense_mapper]: Octree max depth estimated as 14 for resolution 0.050000m and side length 500.000000m
[sequential_replayer_node-1] [INFO] [1775837980.847150618] [slam]: Octree max depth estimated as 13 for resolution 0.075000m and side length 500.000000m
[sequential_replayer_node-1] [INFO] [1775837980.847280984] [slam]: Loading filters configuration from: /home/ynava/workspace/build/ros2_ws/install/slam_ros2/share/slam_ros2/config/icp/active_estimation_filters.yaml
[sequential_replayer_node-1] [INFO] [1775837980.847514561] [slam]: Initialized PointCloudInertialLocalizer with filters configuration from: /home/ynava/workspace/build/ros2_ws/install/slam_ros2/share/slam_ros2/config/icp/active_estimation_filters.yaml
[sequential_replayer_node-1] [INFO] [1775837980.854294027] [trajectory_fuser]: Using YAML backend for static coordinate frame transforms.
[sequential_replayer_node-1] [INFO] [1775837980.855371226] [trajectory_fuser]: No GNSS configuration found. Trajectory fusion will run in SLAM+IMU-only mode.
[sequential_replayer_node-1] [INFO] [1775837980.855463451] [trajectory_fuser]: TrajectoryFusion configured without GNSS. GNSS updates will be ignored.
[sequential_replayer_node-1] [INFO] [1775837980.855959443] [trajectory_fuser]: TrajectoryFusion GNSS subscriptions are disabled (no GNSS configuration).
[sequential_replayer_node-1] [INFO] [1775837981.008596534] [sequential_replayer]: Elapsed wall time: 0.001 seconds, Elapsed bag time: 0.000 / 150.850 seconds. Processing rate = 0.000
[sequential_replayer_node-1] [INFO] [1775837981.046657880] [sequential_replayer]: No initial guess available
[sequential_replayer_node-1] [INFO] [1775837981.046694168] [sequential_replayer]: Searching initial guess...
[sequential_replayer_node-1] [INFO] [1775837981.046751748] [sequential_replayer]: Initial guess: TrajPoint(stamp: 2022-03-03 11:08:38.997857000
[sequential_replayer_node-1]  Parent Frame ID: map
[sequential_replayer_node-1]  Child Frame ID: tip
[sequential_replayer_node-1]  Translation: [0 0 0]
[sequential_replayer_node-1]  Rotation: [0 0 0 1]
[sequential_replayer_node-1]  Linear Velocity: [0 0 0]
[sequential_replayer_node-1]  Angular Velocity: [0 0 0])
[sequential_replayer_node-1]  Accelerometer Bias: [0 0 0])
[sequential_replayer_node-1]  Gyroscope Bias: [0 0 0])
[sequential_replayer_node-1] [INFO] [1775837981.046759675] [sequential_replayer]: Bootstrapping map...
[sequential_replayer_node-1] [INFO] [1775837981.048333076] [sequential_replayer]: Map bootstrapped
[sequential_replayer_node-1] [WARN] [1775837981.057107135] [sequential_replayer]: Failed to update velocities during localization.
[sequential_replayer_node-1] [ERROR] [1775837981.057134438] [sequential_replayer]: Failed to localize.
[sequential_replayer_node-1] [ERROR] [1775837981.057167275] [sequential_replayer]: Failed to process point cloud.
[sequential_replayer_node-1] [INFO] [1775837981.057184366] [sequential_replayer]: Elapsed wall time: 0.050 seconds, Elapsed bag time: 0.100 / 150.850 seconds. Processing rate = 2.007
[sequential_replayer_node-1] [INFO] [1775837981.106398954] [sequential_replayer]: Elapsed wall time: 0.099 seconds, Elapsed bag time: 0.200 / 150.850 seconds. Processing rate = 2.020
[sequential_replayer_node-1] [WARN] [1775837981.106471863] [sequential_replayer]: Cannot estimate T_enu_map because no ENU trajectory point exists at the SLAM timestamp and interpolation is not possible.
...
```

</details>
