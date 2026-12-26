//! Shared settings for the Spatial Atlas development environment.

use anyhow::{Context, Result, ensure};
use std::{ffi::OsString, path::PathBuf};

pub const WORKSPACE_NAME: &str = "SpatialAtlas";
pub const WORKSPACE_DIRECTORIES: &[&str] = &["datasets"];

pub const BASH_SHORTCUTS: &str = "monorepo/cli_shortcuts.bash";
pub const ENV_FILE: &str = ".config/spatial-atlas/env.bash";
pub const WORKSPACE_ENV_VAR: &str = "SPATIAL_ATLAS_DIR_PATH";

pub const GITHUB_ORG: &str = "Spatial-Atlas";
pub const REPOSITORIES: &[&str] = &["monorepo"];

pub const REGISTRY_HOST: &str = "ghcr.io";
const DEV_IMAGE: &str = "devel/solution-ros2-amd64:latest";

/// Build the SSH prefix shared by all Spatial Atlas repository origins.
pub fn build_github_org_ssh_url() -> String {
    // Git uses a colon before the organization in this SSH shorthand.
    format!("git@github.com:{GITHUB_ORG}")
}

/// Build the HTTPS origin accepted for an existing GitHub checkout.
pub fn build_github_repo_https_url(repo_name: &str) -> String {
    // Origin comparison strips the optional .git suffix from the local URL.
    format!("https://github.com/{GITHUB_ORG}/{repo_name}")
}

/// Build the fully qualified image reference used for the registry access check.
pub fn build_dev_image_ref() -> String {
    // GHCR uses the lowercase organization name as the image namespace.
    format!(
        "{REGISTRY_HOST}/{}/{DEV_IMAGE}",
        GITHUB_ORG.to_ascii_lowercase()
    )
}

/// Require an absolute `HOME` path for the host configuration files.
pub(super) fn resolve_home_dir(home: Option<OsString>) -> Result<PathBuf> {
    let home_dir = PathBuf::from(home.context("HOME is not set")?);
    // A relative HOME would place shell settings under the current directory.
    ensure!(home_dir.is_absolute(), "HOME must be an absolute path");
    Ok(home_dir)
}
