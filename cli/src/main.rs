mod config;
mod container;
mod env;
mod init;
mod record;
mod workspace_utils;

#[cfg(test)]
mod test_cli;

use anyhow::Context;
use clap::Parser;
use cliclack::{Theme, ThemeState, outro_cancel, set_theme};
use std::{path::PathBuf, process::ExitCode};

// Command-line interface for Spatial Atlas host setup
#[derive(Parser)]
#[command(name = "sa", version, about = "Spatial Atlas host setup")]
struct Cli {
    /// Enable verbose output
    #[arg(short, long, global = true)]
    verbose: bool,

    /// Subcommands for the CLI
    #[command(subcommand)]
    command: Commands,
}

#[derive(clap::Subcommand)]
enum Commands {
    /// Record Wayfinder SLAM outputs to an MCAP bag (run in a sourced ROS environment)
    Record {
        /// Output bag directory
        #[arg(short, long, value_name = "PATH")]
        output: PathBuf,
    },
    /// Manage the development container
    Container {
        #[command(subcommand)]
        command: container::Command,
    },
    /// Show the active workspace from the current shell
    Env,
    /// Prepare the development workspace
    Init {
        /// Absolute workspace path (defaults to ~/Spatial-Atlas)
        #[arg(long, value_name = "PATH")]
        workspace: Option<PathBuf>,
    },
}

/// Custom cliclack theme for workspace-related messages
/// Keeps the vertical line continuous by indenting each log symbol and message.
///
/// For example, `cliclack::log::success("Workspace directories ready")` renders as follows.
///
/// ```text
/// Default         ◆  Workspace directories ready
/// WorkspaceTheme  │  ◆  Workspace directories ready
/// ```
struct WorkspaceTheme;

impl Theme for WorkspaceTheme {
    /// Align each log symbol with the vertical bar drawn by cliclack.
    fn format_log(&self, text: &str, symbol: &str) -> String {
        // Use the same color as the bar between messages.
        let bar = self.bar_color(&ThemeState::Submit).apply_to("│");

        // Keep the symbol's original color and leave a blank line after the message (`true`).
        self.format_log_with_spacing(text, &format!("{bar}  {symbol}"), true)
    }
}

fn main() -> ExitCode {
    // Set the workspace theme for consistent CLI output
    set_theme(WorkspaceTheme);

    // Parse CLI arguments and execute the corresponding command
    let cli = Cli::parse();
    if cli.verbose {
        env_logger::Builder::new()
            .filter_level(log::LevelFilter::Debug)
            .init();
    }

    // Execute the selected command and attach context for error reporting.
    let result = match cli.command {
        Commands::Record { output } => record::run(output).context("Recording failed"),
        Commands::Container { command } => container::run(command).context("Container command failed"),
        Commands::Env => env::run().context("Cannot show environment"),
        Commands::Init { workspace } => init::run(workspace).context("Workspace setup failed"),
    };

    // Report the result using cliclack's outro system.
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            // Preserve the original error if cliclack cannot render the cancellation message.
            if outro_cancel(format!("{error:#}")).is_err() {
                eprintln!("{error:#}");
            }
            ExitCode::FAILURE
        }
    }
}
