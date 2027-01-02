//! Development and runtime container lifecycle commands.

use crate::config::host::WORKSPACE_ENV_VAR;
use crate::process::CommandExt;
use anyhow::{Context, Result, ensure};
use std::{env, path::PathBuf, process::Command as ProcessCommand};

/// Container types managed by the CLI.
#[derive(clap::Subcommand)]
pub(super) enum Command {
    /// Manage the development container
    Dev {
        #[command(subcommand)]
        command: DevCommand,
    },
    /// Manage a runtime container using a preset
    Runtime {
        /// Runtime preset (a service name from the Compose configuration)
        #[arg(long, global = true, value_name = "PRESET")]
        preset: Option<String>,
        #[command(subcommand)]
        command: RuntimeCommand,
    },
}

/// Lifecycle operations exposed by `sa container dev`.
#[derive(clap::Subcommand)]
pub(super) enum DevCommand {
    /// Start the development container
    Start,
    /// Recreate the development container
    Recreate,
    /// Open a Bash shell in the development container
    Shell,
    /// Stop the development container
    Stop,
    /// Remove the stopped development container
    Remove,
}

/// Lifecycle operations exposed by `sa container runtime`.
#[derive(clap::Subcommand)]
pub(super) enum RuntimeCommand {
    /// Pull the service image
    Pull,
    /// Create or start the service
    Start,
    /// Open a Bash shell in the running service
    Shell,
    /// Stop the service
    Stop,
    /// Remove the stopped service container
    Remove,
}

/// Build and run the selected container operation with inherited terminal streams.
pub(super) fn run(command: Command) -> Result<()> {
    let mut process_command = match command {
        Command::Dev { command } => build_dev_command(command)?,
        Command::Runtime { preset, command } => build_runtime_command(preset, command)?,
    };

    // Report both failures to launch and unsuccessful exit statuses.
    let status = process_command.status_logged().with_context(|| {
        format!(
            "Cannot run {:?}. Check installation and PATH",
            process_command.get_program()
        )
    })?;
    ensure!(
        status.success(),
        "{:?} failed with {status}",
        process_command.get_program()
    );
    Ok(())
}

/// Build the selected development container operation.
///
/// Start, recreate, and shell resolve the repository from the active workspace, while stop
/// and remove address the container name defined in the dev container config.
fn build_dev_command(dev_command: DevCommand) -> Result<ProcessCommand> {
    // In the examples below, <repository> is the stack checkout and <config>
    // is its .devcontainer/devcontainer.json file.
    // Construct the external command for the requested operation.
    let process_command = match dev_command {
        DevCommand::Start => {
            // Start the development container using the Dev Container CLI.
            // devcontainer up --config "<config>" --workspace-folder "<repository>"
            build_devcontainer_command("up", &[])?
        }
        DevCommand::Recreate => {
            // Ask the Dev Container CLI to replace the existing container.
            // devcontainer up --config "<config>" --workspace-folder "<repository>" --remove-existing-container
            build_devcontainer_command("up", &["--remove-existing-container"])?
        }
        DevCommand::Shell => {
            // Open a Bash shell in the development container.
            // devcontainer exec --config "<config>" --workspace-folder "<repository>" /bin/bash
            build_devcontainer_command("exec", &["/bin/bash"])?
        }
        DevCommand::Stop => {
            // Stop the development container using Docker CLI.
            // docker container stop dev_container
            build_docker_container_command("stop")
        }
        DevCommand::Remove => {
            // Remove the stopped development container using Docker CLI.
            // docker container rm dev_container
            build_docker_container_command("rm")
        }
    };

    Ok(process_command)
}

/// Build an operation for one service in the solution Compose configuration.
fn build_runtime_command(
    preset: Option<String>,
    command: RuntimeCommand,
) -> Result<ProcessCommand> {
    let service = preset.context("Specify a runtime preset with --preset")?;
    ensure!(
        !service.is_empty() && !service.starts_with('-'),
        "Invalid runtime preset"
    );
    let workspace_path = env::var_os(WORKSPACE_ENV_VAR)
        .filter(|value| !value.is_empty())
        .context(format!(
            "{WORKSPACE_ENV_VAR} is unset or empty. Run sa host init and reload ~/.bashrc"
        ))?;
    let compose_file =
        PathBuf::from(workspace_path).join("stack/infrastructure/containers/runtime.compose.yaml");
    ensure!(
        compose_file.is_file(),
        "Compose configuration not found at {}",
        compose_file.display()
    );

    // Select the same Compose file used by the documented manual workflow.
    let mut process_command = ProcessCommand::new("docker");
    process_command
        .arg("compose")
        .arg("--file")
        .arg(compose_file);
    match command {
        // docker compose --file <compose-file> pull <service>
        RuntimeCommand::Pull => {
            process_command.args(["pull", &service]);
        }
        // docker compose --file <compose-file> up --detach <service>
        RuntimeCommand::Start => {
            process_command.args(["up", "--detach", &service]);
        }
        // docker compose --file <compose-file> exec <service> /bin/bash
        RuntimeCommand::Shell => {
            process_command.args(["exec", &service, "/bin/bash"]);
        }
        // docker compose --file <compose-file> stop <service>
        RuntimeCommand::Stop => {
            process_command.args(["stop", &service]);
        }
        // docker compose --file <compose-file> rm --force <service>
        RuntimeCommand::Remove => {
            process_command.args(["rm", "--force", &service]);
        }
    }
    Ok(process_command)
}

/// Build a Dev Container CLI command using the active workspace configuration.
fn build_devcontainer_command(
    subcommand: &str,
    additional_args: &[&str],
) -> Result<ProcessCommand> {
    // Treat an empty workspace export the same as a missing one.
    let workspace_path = env::var_os(WORKSPACE_ENV_VAR)
        .filter(|value| !value.is_empty())
        .context(format!(
            "{WORKSPACE_ENV_VAR} is unset or empty. Run sa host init and reload ~/.bashrc"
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
    let mut process_command = ProcessCommand::new("devcontainer");
    process_command.arg(subcommand);
    process_command.arg("--config").arg(config_path);
    process_command
        .arg("--workspace-folder")
        .arg(repository_path);

    // Append any operation-specific flags or command to execute.
    process_command.args(additional_args);

    Ok(process_command)
}

/// Build a Docker lifecycle command for the fixed name in .devcontainer/devcontainer.compose.yaml.
fn build_docker_container_command(subcommand: &str) -> ProcessCommand {
    let mut process_command = ProcessCommand::new("docker");
    process_command.args(["container", subcommand, "dev_container"]);
    process_command
}
