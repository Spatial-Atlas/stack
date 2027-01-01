//! Core build settings and workflow paths.

use anyhow::{Context, Result, ensure};
use serde::Deserialize;
use std::{collections::HashSet, fs, path::Path};

pub const BUILD_SCRIPT: &str = "source/infrastructure/compilation/build_packages.sh";
pub const ROS_SETUP: &str = "/opt/ros/jazzy/setup.bash";

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildConfig {
    pub core: CoreConfig,
    pub ros2: RosConfig,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoreConfig {
    pub packages: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RosConfig {
    pub packages_skip: Vec<String>,
}

pub fn load_build_config(path: &Path) -> Result<BuildConfig> {
    let load = || -> Result<BuildConfig> {
        let text = fs::read_to_string(path)?;
        let config: BuildConfig = toml::from_str(&text)?;
        // Each list must contain unique, nonempty package names with only ASCII letters, digits, underscores, or hyphens.
        for packages in [&config.core.packages, &config.ros2.packages_skip] {
            let mut seen = HashSet::new();
            for package in packages {
                ensure!(!package.is_empty(), "package name must not be empty");
                ensure!(
                    package
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-'),
                    "invalid characters in package name {package:?}"
                );
                ensure!(seen.insert(package), "duplicate package name {package:?}");
            }
        }
        Ok(config)
    };
    load().with_context(|| format!("Cannot load {}", path.display()))
}
