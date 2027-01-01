# Wayfinder Interfaces

## ROS interfaces

### Inputs

| Topic | Message type | Typical rate | Frame |
|---|---|---|---|
| `sensors.lidar.transport.topic` (example: `/rslidar_points`) | `sensor_msgs/msg/PointCloud2` | `sensors.lidar.frequency` (example: 10 Hz) | `coordinate_frames.robot.lidar` (example: `rslidar`) |
| `sensors.imu.transport.topic` (example: `/robot/imu`) | `sensor_msgs/msg/Imu` | `sensors.imu.frequency` (example: 100 Hz) | `coordinate_frames.robot.imu` (example: `imu`) |
| `sensors.gnss.transport.gnss1_topic` (example: `/fixposition/gnss1`) | `sensor_msgs/msg/NavSatFix` or `gps_msgs/msg/GPSFix` | `sensors.gnss.frequency` (example: 1 Hz) | `coordinate_frames.robot.gnss1` (example: `GNSS1`) |
| `sensors.gnss.transport.gnss2_topic` (dual GNSS only, example: `/fixposition/gnss2`) | `sensor_msgs/msg/NavSatFix` or `gps_msgs/msg/GPSFix` | `sensors.gnss.frequency` (example: 1 Hz) | `coordinate_frames.robot.gnss2` (example: `GNSS2`) |

Notes:
- Topic names, rates, and frame IDs come from the selected sensor configuration YAML.
- In `offline` mode these messages are replayed by `sequential_replayer_node` from the dataset.
- In `online` mode these messages are expected from live drivers or `ros2 bag play`.

### Outputs

| Topic | Description | Typical rate | Frame | Message type |
|---|---|---|---|---|
| `/slam/trajectory/T_map_robot` | 6DoF transform `T_map_robot`. | LiDAR rate | `map` | `geometry_msgs/msg/PoseStamped` |
| `/slam/trajectory/TrajPoint_map_robot` | 12DoF state `T_map_robot` (pose + twist). | LiDAR rate | `map` | `kinematics_ros2_msgs/msg/TrajPoint` |
| `/slam/trajectory/path_T_map_robot` | Trajectory of `T_map_robot` (Sub-set). | LiDAR rate | `map` | `nav_msgs/msg/Path` |
| `/slam/sensors/deskewed_point_cloud` | Deskewed LiDAR cloud before filtering. | LiDAR rate (when deskewing is enabled) | base frame | `sensor_msgs/msg/PointCloud2` |
| `/slam/sensors/filtered_point_cloud` | Deskewed+Filtered LiDAR cloud. | LiDAR rate | base frame | `sensor_msgs/msg/PointCloud2` |
| `/slam/sensors/registered_point_cloud` | Filtered cloud registered in map frame. | LiDAR rate | `map` | `sensor_msgs/msg/PointCloud2` |
| `/slam/map/point_cloud` | Map point cloud (latched). Late-joining subscribers receive the most recently published map. | on map load or publish request (latched) | `map` | `sensor_msgs/msg/PointCloud2` |
| `/slam/map/axis_aligned_bounding_box` | Map Axis-Oriented Bounding Box. Also published by an explicit map publish request when available. | LiDAR rate | `map` | `visualization_msgs/msg/Marker` |
| `/slam/map/origin_pose` | Origin pose of the map. Also published on map load or an explicit map publish request. | LiDAR rate | `map` | `geometry_msgs/msg/PoseStamped` |
| `/slam/operation_mode` | SLAM operation mode state. | on change (latched) | N/A | `slam_ros2_msgs/msg/OperationModeStamped` |
| `/slam/localization_quality` | SLAM localization quality state. | LiDAR rate | N/A | `slam_ros2_msgs/msg/LocalizationQualityStamped` |
| `/trajectory_fuser/fusion_anchoring_mode` | Trajectory-fusion anchoring mode state. | on change (latched) | N/A | `slam_ros2_msgs/msg/FusionAnchoringModeStamped` |
| `/trajectory_fuser/trajectory/T_enu_robot` | 6DoF transform `T_enu_robot`. | max(GNSS, LiDAR) rate | `enu` | `geometry_msgs/msg/PoseStamped` |
| `/trajectory_fuser/fusion_master` | Trajectory-fusion master source/state (current fusion-status indicator). | on change | N/A | `slam_ros2_msgs/msg/FusionMasterStamped` |
| `/trajectory_fuser/operation_mode` | Trajectory-fusion operation mode state. | on change (latched) | N/A | `slam_ros2_msgs/msg/GenericOperationModeStamped` |
| `/trajectory_fuser/trajectory/TrajPoint_enu_robot` | 12DoF state `T_enu_robot` (pose + twist). | max(GNSS, LiDAR) rate | `enu` | `kinematics_ros2_msgs/msg/TrajPoint` |
| `/trajectory_fuser/trajectory/path_T_enu_robot` | Trajectory of `T_enu_robot` (Sub-set). | max(GNSS, LiDAR) rate | `enu` | `nav_msgs/msg/Path` |
| `/trajectory_fuser/trajectory/T_utm_robot` | 6DoF transform `T_utm_robot`. | max(GNSS, LiDAR) rate | `utm` | `geometry_msgs/msg/PoseStamped` |
| `/trajectory_fuser/trajectory/T_lla_robot` | 6DoF transform `T_lla_robot` (geodetic output). | max(GNSS, LiDAR) rate | geodetic (LLA) | `sensor_msgs/msg/NavSatFix` |
| `/trajectory_fuser/trajectory/T_enu_map` | 6DoF transform `T_enu_map`. | max(GNSS, LiDAR) rate | `enu` | `geometry_msgs/msg/PoseStamped` |
| `/trajectory_fuser/geodesy/metadata` | ENU geodetic reference metadata (ENU origin and UTM linkage). | latched | `enu` / `utm` metadata | `geodetic_ros2_msgs/msg/GeodeticFrameMetadata` |
| `/dense_mapper/operation_mode` | Dense-mapping operation mode state. | on change (latched) | N/A | `slam_ros2_msgs/msg/GenericOperationModeStamped` |
| `/dense_mapper/map_point_cloud` | Dense map point cloud from integrated measurements. | 2.0s | `map` | `sensor_msgs/msg/PointCloud2` |
| `/tf` | Dynamic transform tree updates. | dynamic | map/enu/base tree | `tf2_msgs/msg/TFMessage` |
| `/tf_static` | Static transform tree updates (latched). | static (latched) | static base-to-sensor tree | `tf2_msgs/msg/TFMessage` |

## Client API

The `wayfinder_api` package provides a stable integration surface on top of ROS2 services/topics.

![Wayfinder System API](../../../pictures/system_api.png)

High-level API capabilities:
- Fetching data in "consumable" types (e.g. obtaining a TransformSe3 instead of a low-level ROS2 message).
- Read trajectory/state estimates in local Cartesian and geo-referenced coordinates.
- Access transforms in `map`, `enu`, `utm`, and `lla` contexts.
- Access to system health reports.

We strongly suggest relying on this API, as it:

- Abstracts low-level ROS2 routing details from applications.
- Offers task-oriented methods (load/save/workflow start) instead of per-node orchestration.
- Keeps customer integrations resilient to internal refactors in Wayfinder.

### Structure

Main classes:

- `WayfinderClient`: top-level facade that aggregates all clients.
- `MapClient`: map I/O actions (load/save) through orchestrator-facing services.
- `WorkflowClient`: high-level workflow actions (build-map workflow and relocalize workflow).
- `TrajectoryClient`: trajectory/state subscriptions and one-shot fetches for estimates.
- `ServiceRegistry` / `TopicRegistry`: central mapping of logical API routes to concrete ROS service/topic IDs.

### Main workflows supported

- Build map workflow:
  - API method: `WorkflowClient::spinWorkflowBuildMap(...)`
  - Route: `/orchestrator/workflow_build_map`
  - Purpose: initialize runtime for localization+mapping and trajectory fusion.

- Relocalize workflow:
  - API method: `WorkflowClient::spinWorkflowRelocalize(...)`
  - Route: `/orchestrator/workflow_relocalize_in_prior_map`
  - Purpose: relocalize against a prior map using either GNSS or a manually supplied robot pose as the initial guess.

- Map lifecycle:
  - API methods: `MapClient::loadMapFromFile(...)`, `MapClient::saveMapToFile(...)`, `MapClient::publishMap(...)`
  - Routes: `/orchestrator/load_map_from_file`, `/orchestrator/save_map_to_file`, and `/slam/publish_map` services.
  - Purpose: import/export runtime maps while preserving geodetic anchors within maps, or request publication of all available map topics.

- Trajectory consumption:
  - API methods in `TrajectoryClient` and `WayfinderClient` convenience wrappers.
  - Purpose: consume `T_map_robot`, `T_enu_robot`, `T_utm_robot`, `T_lla_robot` without binding business code to raw topic plumbing.

### Relocalization API

`WorkflowClient::spinWorkflowRelocalize(...)` accepts a `RelocalizationOptions` object. The initial guess is mandatory and is represented by one of two typed alternatives:

- `GnssInitialGuess`: instructs Wayfinder to obtain the initial guess from GNSS.
- `ManualInitialGuess`: supplies `T_map_robot_`, the robot pose expressed in the configured map frame. Its parent and child frame IDs must match the configured map and robot base frames, and the transform must contain a finite translation and a valid quaternion.

GNSS-assisted relocalization:

```cpp
using namespace spatial_atlas::wayfinder_api;

const RelocalizationOptions options{GnssInitialGuess{}};
const bool success = wayfinderClient.workflow_.spinWorkflowRelocalize(options);
```

Relocalization from a manual pose:

```cpp
using namespace spatial_atlas::wayfinder_api;

const slam::TransformSe3 initialGuess_T_map_robot{/* map frame, base frame, translation, rotation */};
const RelocalizationOptions options{
    ManualInitialGuess{.T_map_robot_ = initialGuess_T_map_robot},
    slam::OperationMode::kLocalization};
const bool success = wayfinderClient.workflow_.spinWorkflowRelocalize(options);
```

The operation mode defaults to `slam::OperationMode::kLocalization`. Service-discovery and response timeouts remain optional arguments of `spinWorkflowRelocalize(...)`; they are not part of `RelocalizationOptions`.

### Examples and what each one does

#### `example_load_map_from_file.cpp`

Loads a `.tmap` map file through `MapClient`.

After a successful `MapClient::loadMapFromFile(...)` call, the SLAM node publishes the loaded map topics. The `/slam/map/point_cloud` publication is latched, so subscribers that connect after the API call still receive the loaded map point cloud.

<details>
<summary>Run example</summary>

```bash
ros2 run wayfinder_api example_load_map_from_file --ros-args -p file_path:="/path/to/maps/site_map.tmap"
```

</details>

#### `example_save_map_to_file.cpp`

Saves the current runtime map to a `.tmap` file through `MapClient`.

<details>
<summary>Run example</summary>

```bash
ros2 run wayfinder_api example_save_map_to_file --ros-args -p file_path:="/path/to/maps/site_map_saved.tmap"
```

</details>

#### `example_workflow_build_map.cpp`

Starts the build-map workflow through `WorkflowClient`.

<details>
<summary>Run example</summary>

```bash
ros2 run wayfinder_api example_workflow_build_map
```

</details>

#### `example_workflow_relocalize_in_prior_map_with_gnss.cpp`

Starts the relocalization workflow with `GnssInitialGuess`.

Prerequisite:

- A prior map must already be loaded in SLAM before running this workflow.
- See [example_load_map_from_file.cpp](#example_load_map_from_filecpp).

Expected ROS parameters:

- `desired_operation_mode` (string): target SLAM mode after relocalization (for example `Localization`).

<details>
<summary>Run example</summary>

```bash
ros2 run wayfinder_api example_workflow_relocalize_in_prior_map_with_gnss
```

</details>

<details>
<summary>Run example (with explicit arguments)</summary>

```bash
ros2 run wayfinder_api example_workflow_relocalize_in_prior_map_with_gnss --ros-args -p desired_operation_mode:=Localization
```

</details>

#### `example_workflow_relocalize_in_prior_map_with_manual_pose.cpp`

Starts the relocalization workflow with `ManualInitialGuess`. The example accepts the initial robot pose as ROS parameters and constructs `T_map_robot_` before calling the API.

Prerequisite:

- A prior map must already be loaded in SLAM before running this workflow.
- The example uses `map` and `base` as the map and robot base frame IDs.

Expected ROS parameters:

- `desired_operation_mode` (string): target SLAM mode after relocalization.
- `manual_initial_guess.position` (three-element double array): translation `[x, y, z]` in meters.
- `manual_initial_guess.orientation_xyzw` (four-element double array): quaternion coefficients `[x, y, z, w]`; the default represents the identity rotation.

<details>
<summary>Run example</summary>

```bash
ros2 run wayfinder_api example_workflow_relocalize_in_prior_map_with_manual_pose --ros-args \
  -p manual_initial_guess.position:="[1.0, -2.0, 0.5]" \
  -p manual_initial_guess.orientation_xyzw:="[0.0, 0.0, 0.0, 1.0]"
```

</details>

#### `example_convert_map_file.cpp`

Converts a PLY map into Wayfinder `.tmap` format and optionally embeds geodetic metadata/offsets.

Arguments:

- Positional:
  - `<input_map_file>`: input map path (typically `.ply`).
  - `<output_map_file>`: output map path (`.tmap`).
- Offset source (choose one):
  - `--compute-offset`: estimate map offset from the input point cloud.
  - `--offset-file <offset_file>`: load offset from file.
- Geodetic metadata:
  - `--utm-zone <zone>`: UTM zone string (for example `32N`).
- `--t_enu_map <x,y,z>`: translation component of `T_enu_map`. This can also represent arbitrary altitude offsets caused by differing geoid models across data sources.
- Point cloud coordinate handling:
  - `--apply-offset-to-point-cloud`: whether to apply the selected offset to point coordinates before saving.

<details>
<summary>Run example (offset file)</summary>

```bash
ros2 run wayfinder_api example_convert_map_file "/path/to/maps/input_map.ply" "/path/to/maps/output_map.tmap" --utm-zone 32N --offset-file /path/to/maps/site.offset --t_enu_map x0,y0,z0
```

</details>

<details>
<summary>Run example (computed offset)</summary>

```bash
ros2 run wayfinder_api example_convert_map_file "/path/to/maps/input_map.ply" "/path/to/maps/output_map.tmap" --utm-zone 32N --compute-offset --t_enu_map x0,y0,z0 --apply-offset-to-point-cloud
```

</details>

#### `example_wait_for_one.cpp`

Shows one-shot subscription for a single estimate.

#### `example_continuous_subscription.cpp`

Shows continuous subscription for trajectory estimates.

#### `example_wait_for_geodesy_then_subscribe_T_utm_robot.cpp`

Waits for geodesy readiness, then subscribes to georeferenced trajectory output.
