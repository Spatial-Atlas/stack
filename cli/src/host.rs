use crate::config::host::{
    ENV_FILE, GITHUB_ORG, REPOSITORIES, WORKSPACE_DIRECTORIES, WORKSPACE_ENV_VAR, WORKSPACE_NAME,
};
use crate::process::CommandExt;
use crate::workspace_utils::{self, resolve_home_dir};
use anyhow::{Context, Result, ensure};
use cliclack::{intro, outro};
use std::{
    env, fs,
    io::{self, IsTerminal, Read, Seek, Write},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

#[cfg(test)]
mod tests;

#[derive(clap::Subcommand)]
pub(super) enum HostCommand {
    /// Show the active workspace from the current shell
    Info,
    /// Prepare the development workspace on the host
    Init {
        /// Absolute workspace path (defaults to ~/Spatial-Atlas)
        #[arg(long, value_name = "PATH")]
        workspace: Option<PathBuf>,
    },
}

pub(super) fn run(command: HostCommand) -> Result<()> {
    match command {
        HostCommand::Info => run_info().context("Cannot show environment"),
        HostCommand::Init { workspace } => run_init(workspace).context("Workspace setup failed"),
    }
}

/// Prepares development workspace on the host before the Dev Container starts.
///
/// Checks Git and Docker, creates missing directories, clones missing repositories,
/// and exports the workspace path
/// through a Bash file loaded by ~/.bashrc. Reruns preserve local edits.
///
/// # Errors
///
/// Stops on the first failure, including a conflicting checkout or unexpected
/// Git origin. Completed steps remain in place so setup can be retried.
fn run_init(workspace: Option<PathBuf>) -> Result<()> {
    // Use the requested workspace or the default under HOME.
    let home_dir = resolve_home_dir(env::var_os("HOME"))?;
    let workspace_dir = resolve_workspace_dir(&home_dir, workspace)?;

    intro("Spatial Atlas · Workspace setup")?;

    check_prerequisites()?;
    cliclack::log::success("Verified access to tools (Git and Docker CLI available)")?;

    prepare_workspace(
        &workspace_dir,
        &workspace_utils::build_github_org_https_url(),
    )?;

    configure_bash(&home_dir, &workspace_dir).context("Cannot configure Bash")?;
    cliclack::log::info(
        "Open a new Bash terminal or run source ~/.bashrc to load the workspace path",
    )?;

    // Print summary of workspace setup
    outro(format!("Workspace ready at {}", workspace_dir.display()))?;
    Ok(())
}

/// Check that both command-line tools run.
fn check_prerequisites() -> Result<()> {
    // Verify that Git and Docker are available before creating directories.
    for tool in ["git", "docker"] {
        let status = Command::new(tool)
            .arg("--version")
            .stdout(Stdio::null())
            .status_logged()
            .with_context(|| format!("Cannot run {tool}. Check installation and PATH"))?;
        ensure!(status.success(), "{tool} --version failed");
    }
    Ok(())
}

/// Prepare directories and checkouts.
fn prepare_workspace(workspace_dir: &Path, organization_url: &str) -> Result<()> {
    create_directories(workspace_dir)?;
    cliclack::log::success("Verified workspace directories")?;
    check_out_repositories(workspace_dir, organization_url)?;
    cliclack::log::success("Verified Git repositories")?;
    Ok(())
}

/// Update the generated environment file and its managed source line.
fn configure_bash(home: &Path, workspace: &Path) -> Result<()> {
    // Open the user's Bash configuration file for reading and writing, creating it if necessary.
    let mut bashrc = fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .mode(0o600)
        .open(home.join(".bashrc"))?;

    // Hold the lock while updating the managed source line.
    bashrc.lock()?;
    let mut contents = String::new();
    bashrc.read_to_string(&mut contents)?;

    // Remove any previously managed source lines from the Bash configuration.
    let environment = render_bash_environment(workspace)?;
    let env_file = workspace.join(ENV_FILE);

    // A missing file is normal on first use. Propagate other read errors.
    let existing = match fs::read(&env_file) {
        Ok(bytes) => Some(bytes),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => return Err(error.into()),
    };

    // Determine if the environment file has changed compared to the existing one.
    let changed = existing
        .as_deref()
        .is_some_and(|bytes| bytes != environment.as_bytes());

    // The marker identifies the line managed by sa across workspace changes.
    let marker = " # spatial-atlas env";
    let legacy_source = r#"source "$HOME/.config/spatial-atlas/env.bash""#;
    let env_path = env_file
        .to_str()
        .context("Environment path must be UTF-8")?;
    let bash_source = format!("source '{}'{}", env_path.replace('\'', r"'\''"), marker);
    let source_count = contents
        .lines()
        .filter(|line| line.ends_with(marker))
        .count();
    for warning in find_duplicates(&contents, source_count, workspace, changed) {
        cliclack::log::warning(warning)?;
    }

    // Update the environment file if it is new or has changed.
    if existing.is_none() || changed {
        let config_dir = env_file.parent().context("Missing config directory")?;
        fs::create_dir_all(config_dir)?;

        // Replace the file atomically so a new shell always reads the complete script.
        let mut file = tempfile::NamedTempFile::new_in(config_dir)?;
        file.write_all(environment.as_bytes())?;
        file.persist(env_file)?;
    }

    // Replace previously managed lines when the selected workspace changes.
    let mut updated = String::new();
    for line in contents.lines() {
        if !line.ends_with(marker) && line.trim() != legacy_source {
            updated.push_str(line);
            updated.push('\n');
        }
    }
    updated.push_str(&bash_source);
    updated.push('\n');

    // Write the updated Bash configuration if any changes were made.
    if updated != contents {
        bashrc.rewind()?;
        bashrc.write_all(updated.as_bytes())?;
        bashrc.set_len(updated.len() as u64)?;
    }
    Ok(())
}

/// Export the workspace path.
/// Single quotes keep shell expansions in directory names literal.
fn render_bash_environment(workspace: &Path) -> Result<String> {
    let path = workspace.to_str().context("Workspace path must be UTF-8")?;
    // For a literal apostrophe, close the quotes, escape it, then reopen them.
    let quoted = path.replace('\'', r"'\''");
    Ok(format!("export {WORKSPACE_ENV_VAR}='{quoted}'\n"))
}

/// Use the absolute path from `--workspace` or default to `~/Spatial-Atlas`.
fn resolve_workspace_dir(home: &Path, requested: Option<PathBuf>) -> Result<PathBuf> {
    // Each run selects its own path, even if a previous run wrote env.bash.
    let workspace = requested.unwrap_or_else(|| home.join(WORKSPACE_NAME));
    ensure!(workspace.is_absolute(), "Workspace path must be absolute");
    Ok(workspace)
}

/// Report overlapping settings without executing Bash or changing the selected path.
fn find_duplicates(
    bashrc: &str,
    source_count: usize,
    workspace: &Path,
    env_changed: bool,
) -> Vec<String> {
    let mut warnings = Vec::new();
    if source_count > 1 {
        warnings.push("~/.bashrc loads the workspace environment more than once".to_string());
    }
    // Recognize both NAME=value and export NAME=value in .bashrc.
    let assignment = format!("{WORKSPACE_ENV_VAR}=");
    if bashrc.lines().map(str::trim).any(|line| {
        line.strip_prefix("export ")
            .unwrap_or(line)
            .trim_start()
            .starts_with(&assignment)
    }) {
        warnings.push(format!(
            "~/.bashrc also sets {WORKSPACE_ENV_VAR}. Check for duplicate assignments"
        ));
    }
    // The current shell may still have a different path loaded.
    let active = env::var_os(WORKSPACE_ENV_VAR).map(PathBuf::from);
    if env_changed || active.as_deref().is_some_and(|path| path != workspace) {
        warnings.push(format!(
            "Workspace settings differ. Using {} and leaving existing workspaces in place",
            workspace.display()
        ));
    }
    warnings
}

/// Create missing workspace folders and leave their existing contents untouched.
fn create_directories(workspace_dir: &Path) -> Result<()> {
    // Create necessary directories within the workspace
    for name in WORKSPACE_DIRECTORIES {
        let directory = workspace_dir.join(name);
        fs::create_dir_all(&directory)
            .with_context(|| format!("Cannot create {}", directory.display()))?;
    }
    Ok(())
}

/// Verify or clone each repository and group the results for verbose output.
fn check_out_repositories(workspace_dir: &Path, organization_url: &str) -> Result<()> {
    // Ensure that required Git repositories are checked out within the workspace
    let mut existing = Vec::new();
    let mut cloned = Vec::new();
    for &repo_name in REPOSITORIES {
        match ensure_checkout(workspace_dir, repo_name, organization_url)? {
            Checkout::Existing => existing.push(repo_name),
            Checkout::Cloned => cloned.push(repo_name),
        }
    }

    log::debug!("{}", format_repository_summary(&existing, &cloned));
    Ok(())
}

/// Format a summary of existing and newly cloned repositories.
fn format_repository_summary(existing: &[&str], cloned: &[&str]) -> String {
    let mut summary = String::from("Git repositories");
    for (label, repos) in [("Existing", existing), ("Cloned", cloned)] {
        // Omit empty groups, such as cloned repositories on a repeat run.
        if !repos.is_empty() {
            summary.push_str(&format!("\n   {label}: {}", repos.join(", ")));
        }
    }
    summary
}

#[derive(Debug, PartialEq)]
enum Checkout {
    Existing,
    Cloned,
}

/// Ensures that the specified Git repository is checked out within the workspace.
///
/// If the repository already exists, verifies that it is a Git checkout and that the
/// remote origin matches the expected URL. If the repository is missing, clones it.
///
/// # Errors
///
/// Stops on the first failure, including a conflicting checkout or unexpected
/// Git origin.
fn ensure_checkout(
    workspace_dir: &Path,
    repo_name: &str,
    organization_url: &str,
) -> Result<Checkout> {
    let checkout_dir = workspace_dir.join(repo_name);
    let clone_url = format!("{organization_url}/{repo_name}.git");
    if checkout_dir.try_exists()? {
        // Repository already exists, check if it is a valid Git checkout and has the correct origin
        ensure!(
            checkout_dir.join(".git").exists(),
            "{} already exists and is not a Git checkout",
            checkout_dir.display()
        );

        // Check the remote origin URL to ensure it matches the expected repository URL
        let origin_query = Command::new("git")
            .current_dir(&checkout_dir)
            .args(["config", "--local", "--get", "remote.origin.url"])
            .output_logged()?;

        // Convert the origin URL to a comparable format by trimming whitespace and the ".git" suffix
        let origin_url = std::str::from_utf8(&origin_query.stdout)?
            .trim()
            .trim_end_matches(".git");

        // Ensure the remote origin matches the expected URL
        let github_ssh_url = format!(
            "{}/{repo_name}",
            workspace_utils::build_github_org_ssh_url()
        );
        let origin_matches = origin_url == clone_url.trim_end_matches(".git")
            || (organization_url == workspace_utils::build_github_org_https_url()
                && origin_url == github_ssh_url);
        ensure!(
            origin_query.status.success() && origin_matches,
            "Expected {GITHUB_ORG}/{repo_name} as origin in {}. Leaving it unchanged",
            checkout_dir.display()
        );

        return Ok(Checkout::Existing);
    }

    // Repository does not exist, clone it into the workspace
    let status = Command::new("git")
        .args(["clone", "--quiet", &clone_url])
        .arg(&checkout_dir)
        .status_logged()?;
    // Check if the clone operation was successful
    ensure!(
        status.success(),
        "Cannot clone {repo_name}. Check network access and the repository URL, then retry"
    );

    Ok(Checkout::Cloned)
}

/// Show the workspace inherited from the shell without reading saved settings.
fn run_info() -> Result<()> {
    // Treat an empty export as unset, just as the Bash shortcuts do.
    let workspace = env::var_os(WORKSPACE_ENV_VAR).filter(|value| !value.is_empty());
    let message = match &workspace {
        Some(path) => format!("Workspace: {}", path.to_string_lossy()),
        None => {
            format!("{WORKSPACE_ENV_VAR} is unset or empty. Run sa host init or reload ~/.bashrc.")
        }
    };

    // cliclack writes to stderr. Keep redirected stdout plain and pipeable.
    if !io::stdout().is_terminal() || !io::stderr().is_terminal() {
        writeln!(io::stdout().lock(), "{message}")?;
        return Ok(());
    }

    intro("Spatial Atlas · Environment")?;
    if workspace.is_some() {
        cliclack::log::info(message)?;
    } else {
        cliclack::log::warning(message)?;
    }
    outro("")?;
    Ok(())
}
