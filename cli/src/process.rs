//! Execute external commands with consistent verbose diagnostics.

use std::{
    env, io,
    process::{Command, ExitStatus, Output},
};

/// Log external commands before executing them with Rust's standard methods.
pub(crate) trait CommandExt {
    fn status_logged(&mut self) -> io::Result<ExitStatus>;
    fn output_logged(&mut self) -> io::Result<Output>;
}

impl CommandExt for Command {
    fn status_logged(&mut self) -> io::Result<ExitStatus> {
        trace_command(self)?;
        self.status()
    }

    fn output_logged(&mut self) -> io::Result<Output> {
        trace_command(self)?;
        self.output()
    }
}

/// Log the command and its effective working directory without executing it.
fn trace_command(process_command: &Command) -> io::Result<()> {
    if !log::log_enabled!(log::Level::Debug) {
        return Ok(());
    }

    let directory = match process_command.get_current_dir() {
        Some(directory) if directory.is_absolute() => directory.to_path_buf(),
        Some(directory) => env::current_dir()?.join(directory),
        None => env::current_dir()?,
    };
    log::debug!(
        "Running {process_command:?} (working directory: {})",
        directory.display()
    );
    Ok(())
}
