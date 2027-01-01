//! Run development tasks in the workspace prepared by the Dev Container.

use crate::colcon;
use crate::config::{BUILD_SCRIPT, ROS_SETUP, load_build_config};
use anyhow::{Context, Result, ensure};
use clap::{Args, ValueEnum};
use std::{
    env, fs,
    path::{Path, PathBuf},
    process::Command,
};

#[derive(Clone, Copy, ValueEnum, PartialEq)]
enum Target {
    All,
    Core,
    Ros2,
}

#[derive(Args)]
pub(super) struct Selection {
    /// Workspace to process (all runs core first)
    #[arg(value_enum, default_value = "all")]
    target: Target,
    /// Print planned commands or directories without changing anything
    #[arg(long)]
    dry_run: bool,
}

/// Resolve the same root used by build_packages.sh, independent of the caller's directory.
fn resolve_workspace() -> Result<PathBuf> {
    let home = PathBuf::from(env::var_os("HOME").context("HOME is not set")?);
    ensure!(home.is_absolute(), "HOME must be absolute");
    let root = home.join("workspace");
    ensure!(
        root.join(BUILD_SCRIPT).is_file(),
        "Expected {}. Run this command inside the Spatial Atlas Dev Container",
        root.join(BUILD_SCRIPT).display()
    );
    Ok(root)
}

/// Stream tool output to the terminal and propagate both launch and exit failures.
fn run_command(command: &mut Command, description: &str, dry_run: bool) -> Result<()> {
    if dry_run {
        println!("{description}");
        return Ok(());
    }
    log::debug!("{command:?}");
    let status = command
        .status()
        .with_context(|| format!("Cannot start {description}"))?;
    ensure!(status.success(), "{description} returned {status}");
    Ok(())
}

/// Complete core installation before any dependent ROS 2 packages start.
pub(super) fn run_build(selection: Selection, test: bool) -> Result<()> {
    let root = resolve_workspace()?;
    let Selection { target, dry_run } = selection;
    let config = load_build_config(&root.join("source/sa.toml"))?;
    let ros = root.join("build/ros2_ws");
    // Check prerequisites before a potentially expensive core rebuild.
    if target != Target::Core && !dry_run {
        ensure!(
            ros.join("src/ros").is_dir(),
            "Missing ROS 2 workspace setup in {}. Check the container post-create scripts",
            ros.display()
        );
        ensure!(
            !test || ros.join("install/setup.bash").is_file(),
            "Missing ROS 2 installation. Run sa build first"
        );
    }
    if target != Target::Ros2 {
        let mut core = Command::new(root.join(BUILD_SCRIPT));
        // The script takes install, test, format and lint flags in that order.
        core.current_dir(&root).args([
            "source/",
            &config.build_type,
            if config.core.install { "1" } else { "0" },
            if test { "1" } else { "0" },
            "0",
            "0",
            &config.core.packages.join(" "),
        ]);
        core.arg(config.core.jobs.to_string());
        let description = format!(
            "{} {}",
            BUILD_SCRIPT,
            core.get_args()
                .map(|arg| format!("{arg:?}"))
                .collect::<Vec<_>>()
                .join(" ")
        );
        run_command(&mut core, &description, dry_run)?;
    }
    if target != Target::Core {
        let yaml = colcon::render_defaults(&config, &root)?;
        if dry_run {
            println!(
                "Would generate {}/colcon_defaults.yaml\n{yaml}",
                ros.display()
            );
        } else {
            colcon::write_defaults(&ros, &yaml)
                .with_context(|| format!("Cannot update {}/colcon_defaults.yaml", ros.display()))?;
        }
        run_colcon(&ros, test, dry_run)?;
    }
    Ok(())
}

/// Load the ROS environment in the process that executes colcon.
fn run_colcon(ros: &Path, test: bool, dry_run: bool) -> Result<()> {
    // Keep test-result in the same ROS environment, including after test failures.
    let execute = |args: &[&str]| {
        let mut command = Command::new("bash");
        // Pass the setup path and colcon arguments separately from the shell code.
        command
            .current_dir(ros)
            .args([
                "-c",
                r#"
source "$1" || exit 1
shift
if [[ "$1" != build ]]; then
    source install/setup.bash || exit 1
fi
exec colcon "$@""#,
                "sa",
                ROS_SETUP,
            ])
            .args(args);
        run_command(&mut command, &format!("colcon {}", args.join(" ")), dry_run)
    };
    if !test {
        return execute(&["build"]);
    }
    let result = execute(&["test", "--return-code-on-test-failure"]);
    // Report failures without allowing a successful report to mask a failed test.
    let report = execute(&["test-result"]);
    result.and(report)
}

/// Remove only generated outputs. Preserve workspace roots, source links and defaults.
pub(super) fn run_clean(selection: Selection) -> Result<()> {
    let root = resolve_workspace()?;
    let mut outputs = Vec::new();
    if selection.target != Target::Ros2 {
        outputs.extend(["build/plain_ws/build", "build/plain_ws/install"]);
    }
    if selection.target != Target::Core {
        outputs.extend([
            "build/ros2_ws/build",
            "build/ros2_ws/install",
            "build/ros2_ws/log",
        ]);
    }
    // Validate every path before deleting anything. A linked parent could redirect
    // an otherwise allowlisted path into a checkout or a data directory.
    ensure!(
        !root.is_symlink(),
        "Refusing to clean a linked workspace at {}",
        root.display()
    );
    for output in &outputs {
        let mut path = root.clone();
        for part in output.split('/') {
            path.push(part);
            let metadata = match fs::symlink_metadata(&path) {
                Ok(metadata) => metadata,
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => break,
                Err(error) => {
                    return Err(error)
                        .with_context(|| format!("Cannot inspect {}", path.display()));
                }
            };
            ensure!(
                metadata.is_dir(),
                "Refusing to clean through a link or file at {}",
                path.display()
            );
        }
    }
    for output in outputs {
        let path = root.join(output);
        if selection.dry_run {
            println!("Would remove {}", path.display());
        } else if path.try_exists()? {
            fs::remove_dir_all(&path)
                .with_context(|| format!("Cannot remove {}", path.display()))?;
            println!("Removed {}", path.display());
        }
    }
    Ok(())
}
