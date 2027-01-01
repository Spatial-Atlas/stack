# Wayfinder Overview

Wayfinder is a positioning solution that leverages LiDAR, IMU, and GNSS data to estimate a robot's trajectory and build a map of its environment.

## Capabilities

- Localization and mapping:
  - Outputs 12DoF trajectories (Pose + Twist) in local Cartesian coordinates.
  - Outputs 12DoF trajectories (Pose + Twist) in geo-referenced coordinates (LLA, UTM, ENU).
  - Operates with an end-to-end latency <= 30 ms (x86) and <= 80 ms (arm64).
  - Operates in GNSS-enabled and GNSS-denied environments.
  - Operates in areas up to 500 x 500 m (max 250,000 m2).
  - Operates in static or semi-static environments.
  - Handles aggressive motions.
  - Builds dense 3D maps.
- Features to ease integration:
  - Adapter for robot coordinate system.
  - Compatible with arm64 and x86 micro-architectures.

## Coordinate frames

Wayfinder uses both local Cartesian and geo-referenced frames:

- `lla`: geodetic latitude/longitude/altitude output (`T_lla_robot`).
- `utm`: projected global metric frame (`T_utm_robot`).
- `enu`: local East-North-Up geo-referenced frame (`T_enu_robot`, `T_enu_map`).
- `map`: local Cartesian frame used by SLAM for localization/mapping products (`T_map_robot`).
- `base`: robot body frame (the frame of the estimated robot pose).

In practice:
- SLAM runs in `map`.
- Trajectory fusion connects `map` to geodetic frames (`enu`, `utm`, `lla`) using IMU + GNSS.
- Transform broadcaster publishes static base-to-sensor transforms and dynamic transforms needed by downstream nodes.

![Coordinate Frames](../../../pictures/coordinate_frames.png)

Legend:

- Transform notation: `T_parent_child`
- Colors:
  - Blue: local Cartesian frame (e.g. `map`, `enu`)
  - Green: robot frame (`robot base`)
  - Orange: sensor frames (`lidar`, `imu`, `gnss1`, `gnss2`)
  - Purple: geo-referenced frames (`enu`, `utm`, `lla`)
- Lines:
  - Dashed line: dynamic transform (`*T_map_robot*`, `*T_enu_*`, `*T_utm_robot*`, `*T_lla_robot*`)
  - Solid line: static transform (`*T_base_*`)


## System Architecture

Wayfinder is composed by the following modules:

- SLAM (`slam_node`): point cloud-inertial localization and mapping.
- Trajectory fusion (`trajectory_fusion_node`): fuses SLAM trajectory with inertial/GNSS constraints.
- Transform broadcaster (`transform_broadcaster_node`): publishes dynamic/static TF.
- Dense mapper (`dense_mapping_node`): accumulates and publishes dense point-cloud maps (**Optional**).

The following diagram depicts the data-flow between them:

![Wayfinder System Architecture](../../../pictures/system_architecture.png)

## Runtime modes

| Runtime mode | Description |
|---|---|
| `offline` | Coupled / sequential / lock-step mode: Wayfinder modules and data replay run in the same process to process the data in a deterministic manner at the maximum rate. |
| `online` | Decoupled mode: Wayfinder modules and data replay/drivers run as separate processes (typically in different terminals). |

## Map files

Wayfinder currently uses a custom map file format with `.tmap` extension.

We strongly recommend saving maps in `.tmap` because this format stores map data and geodetic anchoring information in a clear, Wayfinder-native representation.

Wayfinder also supports importing map data from PLY files (binary and ASCII) through map conversion tools.
However, saving map data as PLY discards essential Wayfinder metadata such as geodetic anchors.

Important lifecycle note:

- `.tmap` is a temporary format for the current integration phase.
- Data migration/versioning for future format evolution will be tackled as part of productization.
