//! Run development tasks in the workspace prepared by the Dev Container.

use crate::config::build::{load_build_config, BUILD_SCRIPT, ROS_SETUP};
use anyhow::{ensure, Context, Result};
use clap::{Args, ValueEnum};
use std::{
    env, fs,
    io::Write,
    os::unix::fs::symlink,
    path::{Path, PathBuf},
    process::Command as ProcessCommand,
};

#[derive(Clone, Copy, ValueEnum, PartialEq)]
enum Target {
    All,
    Core,
    Ros2,
}

#[derive(clap::Subcommand)]
pub(super) enum Command {
    /// Set up core and/or ROS 2 workspaces
    Setup(Selection),
    /// Build core libraries and/or ROS 2 packages
    Build(Selection),
    /// Run core and/or ROS 2 tests
    Test(Selection),
    /// Remove generated build outputs
    Clean(Selection),
}

pub(super) fn run(command: Command) -> Result<()> {
    match command {
        Command::Setup(selection) => run_setup(selection),
        Command::Build(selection) => run_build(selection, false),
        Command::Test(selection) => run_build(selection, true),
        Command::Clean(selection) => run_clean(selection),
    }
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
fn run_command(command: &mut ProcessCommand, description: &str, dry_run: bool) -> Result<()> {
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

/// Prepare the selected workspaces; core setup runs first when both are selected.
fn run_setup(selection: Selection) -> Result<()> {
    let workspace_path = resolve_workspace()?;
    match selection.target {
        Target::All => {
            setup_core(&workspace_path, selection.dry_run)?;
            setup_ros2(&workspace_path, selection.dry_run)
        }
        Target::Core => setup_core(&workspace_path, selection.dry_run),
        Target::Ros2 => setup_ros2(&workspace_path, selection.dry_run),
    }
}

/// Create the core build and installation directories.
fn setup_core(workspace_path: &Path, dry_run: bool) -> Result<()> {
    for name in ["build", "install"] {
        let directory_path = workspace_path.join("build/plain_ws").join(name);
        if dry_run {
            println!("Create {}", directory_path.display());
        } else {
            fs::create_dir_all(&directory_path)
                .with_context(|| format!("Cannot create {}", directory_path.display()))?;
        }
    }
    Ok(())
}

/// Prepare the ROS 2 workspace, colcon defaults, and shell environment.
///
/// This follows the container's post-create setup: link the source tree, generate
/// colcon defaults, initialize colcon, and configure future interactive shells.
/// A dry run describes these operations without making changes.
fn setup_ros2(workspace_path: &Path, dry_run: bool) -> Result<()> {
    // All generated ROS files live under build; the source tree remains in the checkout.
    let ros_build_path = workspace_path.join("build/ros2_ws");
    let ros_source_link_path = ros_build_path.join("src/ros");
    let defaults_template_path =
        workspace_path.join("source/infrastructure/compilation/ros2/colcon_defaults.yaml.in");
    let defaults_path = ros_build_path.join("colcon_defaults.yaml");
    let home_path = workspace_path
        .parent()
        .context("Workspace has no home directory")?;
    let bashrc_path = home_path.join(".bashrc");

    // Report every planned step before returning, without checking or changing its inputs.
    if dry_run {
        println!(
            "Create {} and link {} to {}",
            ros_build_path.join("src").display(),
            ros_source_link_path.display(),
            workspace_path.join("source/middleware/ros").display()
        );
        println!(
            "Generate {} from {}",
            defaults_path.display(),
            defaults_template_path.display()
        );
        println!("Run colcon info in {}", ros_build_path.display());
        println!(
            "Update {} with ROS 2 environment settings",
            bashrc_path.display()
        );
        return Ok(());
    }

    // Point colcon at the repository packages
    fs::create_dir_all(ros_build_path.join("src"))
        .with_context(|| format!("Cannot create {}", ros_build_path.join("src").display()))?;
    // Create a symbolic link from the ROS source directory to the build workspace if it doesn't exist yet.
    if !ros_source_link_path.is_symlink() {
        symlink(
            workspace_path.join("source/middleware/ros"),
            &ros_source_link_path,
        )
        .with_context(|| format!("Cannot create {}", ros_source_link_path.display()))?;
    }
    // Substitute the configured toolchain into the shared colcon defaults template.
    // If no override is set, use the toolchain provided by this checkout.
    let cmake_toolchain_path = env::var("CMAKE_TOOLCHAIN_FILE").unwrap_or_else(|_| {
        workspace_path
            .join("source/infrastructure/compilation/cpp/toolchain.cmake")
            .display()
            .to_string()
    });
    let file_contents = fs::read_to_string(&defaults_template_path)
        .with_context(|| format!("Cannot read {}", defaults_template_path.display()))?;
    let defaults_contents = file_contents.replace("${CMAKE_TOOLCHAIN_FILE}", &cmake_toolchain_path);
    fs::write(&defaults_path, defaults_contents)
        .with_context(|| format!("Cannot write {}", defaults_path.display()))?;

    // Initialize colcon after sourcing ROS in a child shell, leaving this process unchanged.
    let mut colcon_command = ProcessCommand::new("bash");
    colcon_command.current_dir(&ros_build_path).args([
        "-c",
        "source \"$1\" && exec colcon info",
        "sa",
        ROS_SETUP,
    ]);
    run_command(&mut colcon_command, "colcon info", false)?;

    // Configure future interactive shells; every setup run appends these lines.
    // The workspace setup file becomes available after the first ROS 2 build.
    let mut bashrc_file = fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&bashrc_path)
        .with_context(|| format!("Cannot open {}", bashrc_path.display()))?;
    writeln!(
        bashrc_file,
        "\nexport RMW_IMPLEMENTATION=rmw_zenoh_cpp\nsource {ROS_SETUP}\nsource {}/install/setup.bash\nexport RCUTILS_COLORIZED_OUTPUT=1",
        ros_build_path.display()
    )
    .with_context(|| format!("Cannot write {}", bashrc_path.display()))?;

    Ok(())
}

/// Complete core installation before any dependent ROS 2 packages start.
pub(super) fn run_build(selection: Selection, test: bool) -> Result<()> {
    let root = resolve_workspace()?;
    let Selection { target, dry_run } = selection;
    let ros = root.join("build/ros2_ws");
    let config = if target != Target::Ros2 || !test {
        Some(load_build_config(&root.join("source/workspace.toml"))?)
    } else {
        None
    };
    // Check prerequisites before a potentially expensive core rebuild.
    if target != Target::Core && !dry_run {
        ensure!(
            ros.join("src/ros").is_dir(),
            "Missing ROS 2 workspace setup in {}. Run sa workspace setup ros2",
            ros.display()
        );
        ensure!(
            ros.join("colcon_defaults.yaml").is_file(),
            "Missing {}. Run sa workspace setup ros2",
            ros.join("colcon_defaults.yaml").display()
        );
        ensure!(
            !test || ros.join("install/setup.bash").is_file(),
            "Missing ROS 2 installation. Run sa workspace build first"
        );
    }
    if target != Target::Ros2 {
        let config = config
            .as_ref()
            .expect("core commands require build configuration");
        if config.core.packages.is_empty() {
            println!("No core packages selected; skipping core build and tests");
        } else {
            let mut core = ProcessCommand::new(root.join(BUILD_SCRIPT));
            // From $HOME/workspace, a core build with the current workspace.toml
            // package selection runs the equivalent of:
            //
            // ./source/infrastructure/compilation/build_packages.sh \
            //   source/ RelWithDebInfo 1 0 0 0 \
            //   "logging licensing file_handling nabo pointmatcher kinematics_cpp sensors file_handling_flatbuffers slam"
            //
            // The positional arguments are:
            // 1. source/: repository to search for packages.
            // 2. RelWithDebInfo: CMake build type.
            // 3. 1: install each successfully processed package.
            // 4. 0 for build, 1 for test: enable or disable tests.
            // 5. 0: do not run the formatter.
            // 6. 0: do not run the linter.
            // 7. Package list: process selected packages in the configured order.
            //
            // For tests, the script rebuilds packages with tests enabled, runs
            // their tests, and installs each successful package. We omit the
            // eighth argument, so the script defaults to four build threads.
            // It deletes each selected package's existing build directory before
            // compiling and silently skips selected names it cannot find.
            core.current_dir(&root).args([
                "source/",
                "RelWithDebInfo",
                "1",
                if test { "1" } else { "0" },
                "0",
                "0",
                &config.core.packages.join(" "),
            ]);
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
    }
    if target != Target::Core {
        let packages_skip = config
            .as_ref()
            .map_or(&[][..], |config| config.ros2.packages_skip.as_slice());
        run_colcon(&ros, test, dry_run, packages_skip)?;
    }
    Ok(())
}

/// Run the ROS 2 build or tests from `$HOME/workspace/build/ros2_ws`.
///
/// Each colcon invocation runs in Bash after sourcing `/opt/ros/jazzy/setup.bash`.
/// With the current exclusions from `workspace.toml`, a build runs:
///
/// ```text
/// colcon build --packages-skip logging_ros1_msgs pointmatcher_ros1 slam_ros1
/// ```
///
/// If the exclusion list is empty, `--packages-skip` is omitted. Other options
/// come from the workspace's `colcon_defaults.yaml`, generated during container
/// setup from `infrastructure/compilation/ros2/colcon_defaults.yaml.in`. Direct
/// colcon builds do not read `workspace.toml` or automatically apply its exclusions.
///
/// Tests also source the existing workspace's `install/setup.bash`, then run:
///
/// ```text
/// colcon test --return-code-on-test-failure
/// colcon test-result
/// ```
///
/// The report runs even if the test command fails; a test failure remains an
/// error. ROS tests use an existing build and do not rebuild the ROS packages.
fn run_colcon(ros: &Path, test: bool, dry_run: bool, packages_skip: &[String]) -> Result<()> {
    // Keep test-result in the same ROS environment, including after test failures.
    let execute = |args: &[&str]| {
        let mut command = ProcessCommand::new("bash");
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
        let mut args = vec!["build"];
        if !packages_skip.is_empty() {
            args.push("--packages-skip");
            args.extend(packages_skip.iter().map(String::as_str));
        }
        return execute(&args);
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
