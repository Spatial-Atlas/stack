//! Display the workspace inherited from the current shell.

use crate::config::WORKSPACE_ENV_VAR;
use anyhow::Result;
use cliclack::{intro, log, outro};
use std::{
    env,
    io::{self, IsTerminal, Write},
};

/// Show the workspace inherited from the shell without reading saved settings.
pub(super) fn run() -> Result<()> {
    // Treat an empty export as unset, just as the Bash shortcuts do.
    let workspace = env::var_os(WORKSPACE_ENV_VAR).filter(|value| !value.is_empty());
    let message = match &workspace {
        Some(path) => format!("Workspace: {}", path.to_string_lossy()),
        None => format!("{WORKSPACE_ENV_VAR} is unset or empty. Run sa init or reload ~/.bashrc."),
    };

    // cliclack writes to stderr. Keep redirected stdout plain and pipeable.
    if !io::stdout().is_terminal() || !io::stderr().is_terminal() {
        writeln!(io::stdout().lock(), "{message}")?;
        return Ok(());
    }

    intro("Spatial Atlas · Environment")?;
    if workspace.is_some() {
        log::info(message)?;
    } else {
        log::warning(message)?;
    }
    outro("")?;
    Ok(())
}
