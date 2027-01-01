//! Helpers for resolving workspace settings.

use crate::config::host::GITHUB_ORG;
use anyhow::{Context, Result, ensure};
use std::{ffi::OsString, path::PathBuf};

/// Build the HTTPS prefix used to clone public repositories.
pub fn build_github_org_https_url() -> String {
    format!("https://github.com/{GITHUB_ORG}")
}

/// Build the SSH prefix accepted for existing GitHub checkouts.
pub fn build_github_org_ssh_url() -> String {
    format!("git@github.com:{GITHUB_ORG}")
}

/// Require an absolute `HOME` path for the host configuration files.
pub(super) fn resolve_home_dir(home: Option<OsString>) -> Result<PathBuf> {
    let home_dir = PathBuf::from(home.context("HOME is not set")?);
    // A relative HOME would place shell settings under the current directory.
    ensure!(home_dir.is_absolute(), "HOME must be an absolute path");
    Ok(home_dir)
}
