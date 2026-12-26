# Wayfinder Configuration

## Customer configuration

Customer-specific configuration is installed by the Wayfinder customer package:

- `wayfinder_<customer-name>/config/parameters.yaml`

The customer package launch files load this configuration automatically. Each configuration defines:

- `coordinate_frames`: frame names for robot and inertial frames.
- `transforms`: static extrinsics (`T_base_lidar`, `T_base_imu`, optional `T_base_gnss1`, `T_base_gnss2`).
- `sensors`: topic names, message types, rates, and GNSS mode.
- Optional per-platform overrides under `slam.ros__parameters` (for example point cloud deskewing fields).

## Automatic map loading

The orchestrator can load a map automatically during startup through the same coordinated map-loading workflow used by the Wayfinder API:

```yaml
orchestrator:
  ros__parameters:
    initial_state:
      map_file_path: "/path/to/maps/site_map.tmap"
```

The fully qualified ROS parameter name is `initial_state.map_file_path`. The `initial_state` namespace groups values that describe the desired system state after startup.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `initial_state.map_file_path` | string | `""` | Map loaded during system initialization. An empty value disables automatic map loading. |

When the value is empty, the orchestrator skips map loading.

When the value is non-empty, the orchestrator verifies that the file exists and runs the same coordinated map-loading workflow exposed through the Wayfinder API. Each downstream request waits up to 3 seconds for its ROS service to become available and up to 10 seconds for its response.

The path must be accessible from the environment in which Wayfinder runs. Missing files and startup loading failures are reported with Error severity in the orchestrator logs.

To inspect the value received by a running system:

```bash
ros2 param get /orchestrator initial_state.map_file_path
```

## Configuration reminders

- Ensure topic names in YAML match the deployed sensor drivers.
- Ensure frame IDs and static transforms are consistent with the robot TF tree.
- Ensure GNSS mode (`single`/`dual`) matches the physical sensor setup.
- Ensure LiDAR and IMU rates configured in YAML match real acquisition rates.
