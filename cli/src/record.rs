use crate::process::CommandExt;
use anyhow::{Context, Result, bail};
use std::{path::PathBuf, process::Command};

pub fn run(output: PathBuf) -> Result<()> {
    let status = Command::new("ros2")
        .args(["bag", "record", "--storage", "mcap", "--output"])
        .arg(output)
        .args([
            "/tf",
            "/tf_static",
            "/clock",
            "/slam/trajectory/T_map_robot",
            "/slam/trajectory/TrajPoint_map_robot",
            "/slam/trajectory/path_T_map_robot",
            "/slam/sensors/deskewed_point_cloud",
            "/slam/sensors/registered_point_cloud",
            "/slam/sensors/filtered_point_cloud",
            "/slam/map/point_cloud",
            "/slam/map/axis_aligned_bounding_box",
            "/slam/map/origin_pose",
            "/slam/operation_mode",
            "/slam/localization_quality",
            "/trajectory_fuser/trajectory/T_enu_robot",
            "/trajectory_fuser/trajectory/TrajPoint_enu_robot",
            "/trajectory_fuser/trajectory/T_enu_map",
            "/trajectory_fuser/trajectory/T_utm_robot",
            "/trajectory_fuser/trajectory/T_lla_robot",
            "/trajectory_fuser/trajectory/path_T_enu_robot",
            "/trajectory_fuser/geodesy/metadata",
            "/trajectory_fuser/fusion_anchoring_mode",
            "/trajectory_fuser/fusion_master",
            "/trajectory_fuser/operation_mode",
            "/dense_mapper/map_point_cloud",
            "/dense_mapper/operation_mode",
        ])
        .status_logged()
        .context("Could not start ros2; source the ROS environment first")?;
    if !status.success() {
        bail!("ros2 bag record exited with {status}");
    }
    Ok(())
}
