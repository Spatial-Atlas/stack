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
        Command::Start | Command::Shell => {
            // Fetch the workspace path exported by sa init in this shell.
            let workspace_path = env::var_os(WORKSPACE_ENV_VAR)
                // Treat an empty export the same as a missing one.
                .filter(|value| !value.is_empty())
                .context(format!("{WORKSPACE_ENV_VAR} is unset or empty. Run sa init and reload ~/.bashrc"))?;

            // Build path to the stack repo, which contains the Dev Container configuration.
            let repository_path = PathBuf::from(workspace_path).join("stack");

            // Build path to the Dev Container configuration file.
            let config_path = repository_path.join(".devcontainer/devcontainer.json");
            // Fail early if the configured workspace has no dev container.
            ensure!(config_path.is_file(), "Dev container configuration not found at {}", config_path.display());
            
            // Use the Dev Container CLI to start the container or execute a shell.
            let mut process = ProcessCommand::new("devcontainer");

            // Determine the Docker command based on the requested operation.
            let subcommand = if matches!(command, Command::Start) {
                "up"
            } else {
                "exec"
            };
            process.arg(subcommand);

            // Pass paths as separate arguments so spaces remain intact.
            process.arg("--config").arg(config_path);
            process.arg("--workspace-folder").arg(repository_path);

            // Supply the command to execute only for the shell operation.
            if matches!(command, Command::Shell) {
                // Launch Bash inside the running container.
                process.arg("/bin/bash");
            }

            // Return the constructed Dev Container CLI command.
            process
        }
        Command::Stop | Command::Remove => {
            // Docker addresses the fixed name in devcontainer.json directly.
            let mut process = ProcessCommand::new("docker");
            // Select the Docker lifecycle operation and container name.
            process.args(["container", if matches!(command, Command::Stop) { "stop" } else { "rm" }, "dev_container"]);
            // Return the constructed Docker command.
            process
        }
    };
    // Inherit the terminal streams and wait for the subprocess to finish.
    let status = process.status().with_context(|| format!("Cannot run {:?}. Check installation and PATH", process.get_program()))?;
    // Propagate unsuccessful subprocess exit statuses to the CLI caller.
    ensure!(status.success(), "{:?} failed with {status}", process.get_program());
    // Report success only after the external command succeeds.
    Ok(())
}
