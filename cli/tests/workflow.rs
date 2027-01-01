use std::{
    fs,
    os::unix::fs::{PermissionsExt, symlink},
    path::Path,
    process::Command,
};
use tempfile::{TempDir, tempdir};

const CORE: &str = "workspace/build/plain_ws/build";
const ROS: &str = "workspace/build/ros2_ws";
const MINIMAL: &str = "build.core.packages = ['logging', 'slam']";
const CONFIG: &str = "workspace/source/sa.toml";
const SCRIPT: &str = "workspace/source/infrastructure/compilation/build_packages.sh";

/// Give each test its own container layout and a recording core build script.
fn create_workspace() -> TempDir {
    let home = tempdir().unwrap();
    let ros = home.path().join(ROS);
    fs::create_dir_all(ros.join("src/ros")).unwrap();
    fs::write(ros.join("colcon_defaults.yaml"), "{}").unwrap();
    let script = home.path().join(SCRIPT);
    fs::create_dir_all(script.parent().unwrap()).unwrap();
    fs::write(home.path().join(CONFIG), MINIMAL).unwrap();
    fs::write(
        &script,
        r#"#!/bin/sh
echo "$PWD $*" > "$HOME/core.args"
exit "${CORE_EXIT:-0}"
"#,
    )
    .unwrap();
    fs::set_permissions(script, fs::Permissions::from_mode(0o755)).unwrap();
    home
}

/// Run outside the workspace so a missing working-directory change is visible.
fn run_cli(home: &Path) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_sa"));
    command
        .current_dir(home)
        .env("HOME", home)
        .env_remove("CORE_EXIT");
    command
}

/// Verify the build script receives installation, testing and job flags in order.
#[test]
fn selects_core_build_and_test_flags() {
    let home = create_workspace();
    fs::write(
        home.path().join(CONFIG),
        format!("{MINIMAL}\nbuild.core.jobs = 2"),
    )
    .unwrap();
    for (action, flags) in [("build", "1 0 0 0"), ("test", "1 1 0 0")] {
        let output = run_cli(home.path())
            .args([action, "core"])
            .output()
            .unwrap();
        assert!(output.status.success());
        let args = fs::read_to_string(home.path().join("core.args")).unwrap();
        assert!(args.starts_with(&format!(
            "{}/workspace source/ RelWithDebInfo {flags} logging ",
            home.path().display()
        )));
        assert!(args.ends_with(" slam 2\n"));
    }
}

/// A failed core build must stop before the ROS workspace is touched.
#[test]
fn stops_after_core_failure() {
    let home = create_workspace();
    let output = run_cli(home.path())
        .arg("build")
        .env("CORE_EXIT", "17")
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("17"));
    assert!(!home.path().join(ROS).join("log").exists());
}

/// Preview the full sequence without starting any external tools.
#[test]
fn previews_tests_in_dependency_order() {
    let home = create_workspace();
    let output = run_cli(home.path())
        .args(["test", "--dry-run"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let plan = String::from_utf8(output.stdout).unwrap();
    assert!(plan.find("build_packages.sh").unwrap() < plan.find("colcon test ").unwrap());
    assert!(plan.ends_with("colcon test-result\n"));
    assert!(!home.path().join("core.args").exists());
}

/// Repeated cleanup preserves source, setup files and unselected workspaces.
#[test]
fn cleans_only_selected_outputs() {
    let home = create_workspace();
    let core = home.path().join(CORE);
    let ros = home.path().join(ROS);
    fs::create_dir_all(&core).unwrap();
    for name in ["build", "install", "log"] {
        fs::create_dir(ros.join(name)).unwrap();
    }
    assert!(
        run_cli(home.path())
            .args(["clean", "--dry-run"])
            .output()
            .unwrap()
            .status
            .success()
    );
    assert!(ros.join("install").exists());
    for _ in 0..2 {
        assert!(
            run_cli(home.path())
                .args(["clean", "ros2"])
                .output()
                .unwrap()
                .status
                .success()
        );
        for name in ["build", "install", "log"] {
            assert!(!ros.join(name).exists());
        }
        assert!(core.exists());
        assert!(ros.join("src/ros").exists());
        assert!(ros.join("colcon_defaults.yaml").exists());
    }
}

/// Validate the whole plan before removing even the first directory.
#[test]
fn rejects_linked_output_parents() {
    let home = create_workspace();
    let core = home.path().join(CORE);
    fs::create_dir_all(&core).unwrap();
    let data = home.path().join("datasets");
    fs::create_dir_all(data.join("build")).unwrap();
    fs::rename(home.path().join(ROS), home.path().join("original")).unwrap();
    symlink(&data, home.path().join(ROS)).unwrap();
    assert!(
        !run_cli(home.path())
            .arg("clean")
            .output()
            .unwrap()
            .status
            .success()
    );
    assert!(data.join("build").exists());
    assert!(core.exists());
}

/// A missing ROS installation should be reported before rebuilding core.
#[test]
fn checks_ros_installation_before_testing_all() {
    let home = create_workspace();
    let output = run_cli(home.path()).arg("test").output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("sa build"));
    assert!(!home.path().join("core.args").exists());
}

/// Reject invalid options before tools can modify the workspace.
#[test]
fn rejects_invalid_workflow_arguments() {
    let home = create_workspace();
    for args in [
        &["build", "-j", "2"][..],
        &["test", "--jobs", "2"],
        &["build", "--profile", "release"],
        &["test", "unknown"],
        &["clean", "../source"],
    ] {
        let output = run_cli(home.path()).args(args).output().unwrap();
        assert!(!output.status.success());
    }
    assert!(!home.path().join("core.args").exists());
}

/// Use the same file for builds, tests and previews, even outside the source tree.
#[test]
fn applies_repository_settings_to_both_workspaces() {
    let home = create_workspace();
    const SETTINGS: &str = r#"
schema_version = 1
[build]
build_type = "MinSizeRel"
[build.core]
jobs = 3
install = false
packages = ["logging", "sensors"]
[build.ros2]
jobs = 7
"#;
    fs::write(home.path().join(CONFIG), SETTINGS).unwrap();
    // Neither the local file nor a TOML file in the working directory may override it.
    fs::write(
        home.path().join("workspace/source/sa.local.toml"),
        "invalid",
    )
    .unwrap();
    fs::write(home.path().join("sa.toml"), "invalid").unwrap();
    for (action, flag) in [("build", "0"), ("test", "1")] {
        let output = run_cli(home.path())
            .args([action, "core"])
            .output()
            .unwrap();
        assert!(output.status.success(), "{:?}", output.stderr);
        let args = fs::read_to_string(home.path().join("core.args")).unwrap();
        assert!(args.ends_with(&format!(
            "source/ MinSizeRel 0 {flag} 0 0 logging sensors 3\n"
        )));
        let output = run_cli(home.path())
            .args([action, "ros2", "--dry-run"])
            .output()
            .unwrap();
        assert!(output.status.success());
        assert!(String::from_utf8_lossy(&output.stdout).contains("parallel-workers: 7"));
    }
}

/// The repository must supply the package list even when all other settings use defaults.
#[test]
fn requires_repository_package_selection() {
    let home = create_workspace();
    let file = home.path().join(CONFIG);
    fs::remove_file(&file).unwrap();
    for settings in [None, Some(""), Some("[build.core]\njobs = 3")] {
        if let Some(text) = settings {
            fs::write(&file, text).unwrap();
        }
        let output = run_cli(home.path())
            .args(["build", "--dry-run"])
            .output()
            .unwrap();
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains("sa.toml"));
    }
    // Cleanup has its own fixed list of paths and needs no package configuration.
    assert!(
        run_cli(home.path())
            .args(["clean", "--dry-run"])
            .output()
            .unwrap()
            .status
            .success()
    );
}

/// A preview reads the selected settings without replacing the active defaults file.
#[test]
fn previews_defaults_without_writing() {
    let home = create_workspace();
    let yaml = home.path().join(ROS).join("colcon_defaults.yaml");
    let original = fs::read(&yaml).unwrap();
    let output = run_cli(home.path())
        .args(["build", "--dry-run"])
        .output()
        .unwrap();
    let plan = String::from_utf8(output.stdout).unwrap();
    assert!(output.status.success());
    assert!(plan.contains("-DCMAKE_BUILD_TYPE=RelWithDebInfo"));
    assert!(plan.contains("parallel-workers: 4"));
    assert_eq!(fs::read(yaml).unwrap(), original);
}

/// Exercise the real file writer with a stand-in for Bash so CI needs no ROS installation.
#[test]
fn generates_and_refreshes_colcon_defaults() {
    const TOOLCHAIN: &str = "/custom path/toolchain.cmake";
    const SETTINGS: &str = r#"
[build]
build_type = "Debug"
[build.core]
packages = ["logging"]
[build.ros2]
jobs = 2
symlink_install = true
packages_skip = ["skip_me"]
build_testing = true
build_shared_libs = true
event_handlers = ["summary+"]
ctest_args = ["--verbose"]
verbose_results = false
"#;
    let home = create_workspace();
    let ros = home.path().join(ROS);
    let yaml = ros.join("colcon_defaults.yaml");
    let toml = home.path().join(CONFIG);
    fs::write(&toml, SETTINGS).unwrap();
    fs::remove_file(&yaml).unwrap();
    fs::create_dir(ros.join("install")).unwrap();
    fs::write(ros.join("install/setup.bash"), "").unwrap();
    let bash = home.path().join("bash");
    // Assert the file exists before each subprocess runs.
    fs::write(&bash, "#!/bin/sh\ntest -s colcon_defaults.yaml\n").unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    let run = |action| {
        let output = run_cli(home.path())
            .args([action, "ros2"])
            .env("PATH", home.path())
            .env("CMAKE_TOOLCHAIN_FILE", TOOLCHAIN)
            .output()
            .unwrap();
        assert!(output.status.success(), "{:?}", output.stderr);
        serde_yaml_ng::from_slice::<serde_yaml_ng::Value>(&fs::read(&yaml).unwrap()).unwrap()
    };
    let defaults = run("build");
    let build = &defaults["build"];
    assert_eq!(build["parallel-workers"], 2);
    assert_eq!(build["symlink-install"], true);
    assert_eq!(build["packages-skip"][0], "skip_me");
    assert_eq!(build["event-handlers"][0], "summary+");
    let args = build["cmake-args"].as_sequence().unwrap();
    for expected in [
        "-DCMAKE_BUILD_TYPE=Debug",
        "-DBUILD_SHARED_LIBS=ON",
        "-DBUILD_TESTING=ON",
        &format!("-DCMAKE_TOOLCHAIN_FILE={TOOLCHAIN}"),
    ] {
        assert!(args.iter().any(|arg| arg == expected));
    }
    fs::write(&toml, SETTINGS.replace("jobs = 2", "jobs = 5")).unwrap();
    let updated = run("test");
    assert_eq!(updated["test"]["parallel-workers"], 5);
    assert_eq!(updated["build"]["parallel-workers"], 5);
    assert_eq!(updated["test"]["ctest-args"][0], "--verbose");
    assert_eq!(updated["test-result"]["verbose"], false);
}

/// Reject invalid configuration before executing any build tools.
#[test]
fn rejects_invalid_repository_settings() {
    let home = create_workspace();
    for invalid in [
        "[build",
        "schema_version = 2",
        "build.jobs = 2",
        "build.core.jobs = 0",
        "build.ros2.jobs = 0",
        "build.ros2.packages_skip = ['duplicate','duplicate']",
        "build.ros2.generator = ''",
        "build.ros2.unknown = 1",
        "build.profile = 'debug'",
        "profiles.debug.build_type = 'Debug'",
        "build.build_type = 'Invalid'",
        "build.core.install = 0",
        "build.core.packages = []",
        "build.core.packages = ['logging', 'logging']",
        "build.core.packages = ['../source']",
        "build.core.packages = ['logging sensors']",
    ] {
        let text = if invalid.starts_with("build.core.packages") {
            invalid.to_owned()
        } else {
            format!("{MINIMAL}\n{invalid}")
        };
        fs::write(home.path().join(CONFIG), text).unwrap();
        let output = run_cli(home.path())
            .args(["build", "core"])
            .output()
            .unwrap();
        assert!(!output.status.success(), "{invalid}");
        assert!(
            String::from_utf8_lossy(&output.stderr).contains("sa.toml"),
            "{invalid}"
        );
        assert!(!home.path().join("core.args").exists());
    }
}
