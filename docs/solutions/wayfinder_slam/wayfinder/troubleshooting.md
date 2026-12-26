# Wayfinder Troubleshooting

## Known limitations

- The system expects valid calibration and frame definitions in the installed customer configuration.
- Correct operation depends on matching topic names, message types, frame IDs, and extrinsics.
- The system is known to perform better when running with `RMW_Zenoh`.

## Troubleshooting

## Quick checklist

1. Container is running and you can enter it (`docker compose ... exec ... bash`).
2. Correct Wayfinder customer package is launched, for example `wayfinder_<customer_package>`.
3. Required sensor topics exist and have data (`ros2 topic list`, `ros2 topic hz <topic>`).
4. Wayfinder nodes are active (`ros2 node list`).
5. TF tree is present (`ros2 topic echo /tf --once`, `ros2 topic echo /tf_static --once`).
6. Expected outputs are publishing (for example `/slam/trajectory/T_map_robot`, `/trajectory_fuser/trajectory/T_enu_robot`).

## Wayfinder

### No trajectory outputs

Checks:
- Confirm input topics are alive (`ros2 topic list`, `ros2 topic hz <topic>`).
- Confirm the installed customer configuration matches your robot/dataset topic names.
- Confirm TF static transforms (`T_base_*`) are valid and consistent.

### No global (`enu`/`utm`/`lla`) outputs

Checks:
- Confirm GNSS topics are present and valid.
- Confirm GNSS mode (`single`/`dual`) matches the hardware setup.
- Confirm geodetic metadata topic is published: `/trajectory_fuser/geodesy/metadata`.

### No GUIs within container - Authorization required, but no authorization protocol specified

This error appears when launching graphical applications. For example:

```shell
$ geany
Authorization required, but no authorization protocol specified

Geany: cannot open display
```

When the same application is called with `sudo`, the problem does not happen.

The way to address this problem is by giving the `docker` group permissions to access the X server. Hence, run the following command on your host:

```shell
xhost +local:docker
```


### Offline replay issues

Checks:
- Confirm `dataset_path` points to a valid MCAP.
- Confirm bag includes required sensor topics.
- If replaying online, exclude `/tf` and `/tf_static` when needed to avoid transform conflicts.

### Dataset Evaluation - Not Enough IMU Measurements for De-skewing

The system can enter an error state when processing ROS1 datasets migrated to ROS2 (for example, with Python `rosbags`).

This is typically caused by message ordering during migration. Many LiDAR drivers timestamp scans at scan start. Migration tools then sort messages by that timestamp, which can place LiDAR scans before the IMU samples needed for de-skewing. To fix this, reorder LiDAR messages using end-of-scan timestamps so IMU data correctly precedes each scan.

## Containers

### NVIDIA devices are unavailable within containers
In order to access NVIDIA devices within a container, you must [install the NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) in the host system.

We added the flags (`gpus: all`, `runtime: nvidia`, `NVIDIA_VISIBLE_DEVICES` and `NVIDIA_DRIVER_CAPABILITIES`) to the Docker Compose files, but they are commented out by default. To enable NVIDIA access, remove the comments on the following lines:

```yaml
x-solution-base: &solution_base
  ...
  ###   NVIDIA   ###
  # gpus: all         # Uncomment if you want to use NVIDIA GPUs
  # runtime: nvidia   # Uncomment if you want to use NVIDIA GPUs
  ###   NVIDIA   ###
```

```yaml
x-environment-variables-workstation: &environment_variables_workstation
  # <<: *environment_variables_nvidia  # Uncomment if you want to use NVIDIA GPU
```

```yaml
x-environment-variables-robot: &environment_variables_robot
  # <<: *environment_variables_nvidia  # Uncomment if you want to use NVIDIA GPUs
```
