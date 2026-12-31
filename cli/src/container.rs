//! Development container lifecycle commands.

use crate::config::WORKSPACE_ENV_VAR;
use anyhow::{Context, Result, ensure};
use std::{env, path::PathBuf, process::Command as ProcessCommand};

/// Lifecycle operations exposed by `sa container`.
#[derive(clap::Subcommand)]
pub(super) enum Command {
    /// Start the development container
    Start,
    /// Open a Bash shell in the development container
    Shell,
    /// Stop the development container
    Stop,
    /// Remove the stopped development container
    Remove,
}

/// Run the selected container operation and report any subprocess failure.
///
/// Start and shell resolve the repository from the active workspace, while stop
/// and remove address the container name defined in the dev container config.
/// Standard input and output are inherited so the shell remains interactive.
pub(super) fn run(command: Command) -> Result<()> {
    // Construct the external command for the requested operation.
    let mut process = match command {
        Command::Start => build_devcontainer_command("up")?,
        Command::Shell => {
            let mut process = build_devcontainer_command("exec")?;
            process.arg("/bin/bash");
            process
        }
        Command::Stop => build_docker_container_command("stop"),
        Command::Remove => build_docker_container_command("rm"),
    };

    // Run the command and wait for completion.
    // If starting or waiting fails, attach a message naming the program while preserving the original OS error.
    let status = process.status().with_context(|| format!("Cannot run {:?}. Check installation and PATH", process.get_program()))?;

    // Propagate unsuccessful subprocess exit statuses to the CLI caller.
    ensure!(status.success(), "{:?} failed with {status}", process.get_program());

    // Report success only after the external command succeeds.
    Ok(())
}

/// Build a Dev Container CLI command using the active workspace configuration.
fn build_devcontainer_command(subcommand: &str) -> Result<ProcessCommand> {
    // Treat an empty workspace export the same as a missing one.
    let workspace_path = env::var_os(WORKSPACE_ENV_VAR)
        .filter(|value| !value.is_empty())
        .context(format!(
            "{WORKSPACE_ENV_VAR} is unset or empty. Run sa init and reload ~/.bashrc"
        ))?;

    // Build the repository and config paths based on the workspace.
    let repository_path = PathBuf::from(workspace_path).join("stack");
    let config_path = repository_path.join(".devcontainer/devcontainer.json");
    ensure!(
        config_path.is_file(),
        "Dev container configuration not found at {}",
        config_path.display()
    );

    // Pass paths as separate arguments so spaces remain intact.
    let mut process = ProcessCommand::new("devcontainer");
    process.arg(subcommand);
    process.arg("--config").arg(config_path);
    process.arg("--workspace-folder").arg(repository_path);
    Ok(process)
}

/// Build a Docker lifecycle command for the fixed name in .devcontainer/devcontainer.compose.yaml.
fn build_docker_container_command(subcommand: &str) -> ProcessCommand {
    let mut process = ProcessCommand::new("docker");
    process.args(["container", subcommand, "dev_container"]);
    process
}
