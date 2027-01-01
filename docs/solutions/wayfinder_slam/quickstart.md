# Wayfinder SLAM quickstart

## 1. Start a solution container

Complete the [stack quickstart](../../quickstart.md) for CLI and workspace setup, then follow [the runtime container CLI instructions](../../cli/README.md#manage-a-runtime-container) to start a prebuilt workstation or robot container. The development container managed by `sa container dev` is a separate environment.

The commands below run **inside the solution container** and require your customer-specific `wayfinder_<customer-name>` packages. Replace `<customer-name>` with your package suffix.

For dataset playback, place the dataset in `$SPATIAL_ATLAS_DIR_PATH/datasets` on the host. Workstation containers mount it at `/home/sa-user/workspace/datasets`; use that container path in launch commands. You can resolve a dataset path inside the container with `realpath <relative_path>`.

## 2. Run Wayfinder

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

## 3. Visualize results

### RViz

The RViz dashboard provides a 3D view of the active SLAM outputs, including trajectory, map point cloud, and estimated rigid-body transformations.

![RViz Spatial Atlas Dashboard](../../pictures/RViz-SpatialAtlas-Dashboard.png)

RViz file:
- `Foxglove-SpatialAtlas-Dashboard.rviz`

### Foxglove

Run the Foxglove Bridge within a container with:

```shell
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```


The Foxglove dashboard provides a synchronized operational view for runtime monitoring of trajectory, transforms, and map.

![Foxglove Spatial Atlas Dashboard](../../pictures/Foxglove-SpatialAtlas-Dashboard.png)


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
