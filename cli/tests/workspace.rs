use std::{
    fs,
    os::unix::fs::{PermissionsExt, symlink},
    path::Path,
    process::Command,
};
use tempfile::{TempDir, tempdir};

const CORE: &str = "workspace/build/plain_ws/build";
const ROS: &str = "workspace/build/ros2_ws";
const MINIMAL: &str = "core.packages = ['logging', 'slam']\nros2.packages_skip = []";
const CONFIG: &str = "workspace/source/workspace.toml";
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
        .arg("workspace")
        .env("HOME", home)
        .env_remove("CORE_EXIT");
    command
}

/// Verify the build script receives installation and testing flags in order.
#[test]
fn selects_core_build_and_test_flags() {
    let home = create_workspace();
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
        assert!(args.ends_with(" slam\n"));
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
    assert!(String::from_utf8_lossy(&output.stderr).contains("sa workspace build"));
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
fn applies_repository_settings_to_core_workspace() {
    let home = create_workspace();
    const SETTINGS: &str = r#"
[core]
packages = ["logging", "sensors"]
[ros2]
packages_skip = []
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
            "source/ RelWithDebInfo 1 {flag} 0 0 logging sensors\n"
        )));
    }
}

/// The repository must supply the package list even when all other settings use defaults.
#[test]
fn requires_repository_package_selection() {
    let home = create_workspace();
    let file = home.path().join(CONFIG);
    fs::remove_file(&file).unwrap();
    for settings in [None, Some(""), Some("[core]\njobs = 3")] {
        if let Some(text) = settings {
            fs::write(&file, text).unwrap();
        }
        let output = run_cli(home.path())
            .args(["build", "--dry-run"])
            .output()
            .unwrap();
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains("workspace.toml"));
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

/// ROS commands preserve the existing colcon defaults.
#[test]
fn preserves_colcon_defaults_for_ros_commands() {
    let home = create_workspace();
    let ros = home.path().join(ROS);
    let yaml = ros.join("colcon_defaults.yaml");
    const DEFAULTS: &str = "build:\n  symlink-install: true\n";
    fs::write(&yaml, DEFAULTS).unwrap();
    let bash = home.path().join("bash");
    fs::write(&bash, "#!/bin/sh\nexit 0\n").unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    let output = run_cli(home.path())
        .args(["build", "ros2"])
        .env("PATH", home.path())
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(fs::read_to_string(yaml).unwrap(), DEFAULTS);
}

#[test]
fn checks_ros_defaults_before_building_core() {
    let home = create_workspace();
    fs::remove_file(home.path().join(ROS).join("colcon_defaults.yaml")).unwrap();
    let output = run_cli(home.path()).arg("build").output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("colcon_defaults.yaml"));
    assert!(!home.path().join("core.args").exists());
}

/// Reject invalid configuration before executing any build tools.
#[test]
fn rejects_invalid_repository_settings() {
    let home = create_workspace();
    for invalid in [
        "[build",
        "schema_version = 2",
        "build.jobs = 2",
        "core.jobs = 0",
        "ros2.unknown = 1",
        "build.profile = 'debug'",
        "profiles.debug.build_type = 'Debug'",
        "build.build_type = 'Invalid'",
        "core.install = 0",
        "core.packages = ['logging', 'logging']",
        "core.packages = ['../source']",
        "core.packages = ['logging sensors']",
    ] {
        let text = if invalid.starts_with("core.packages") {
            format!("{invalid}\nros2.packages_skip = []")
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
            String::from_utf8_lossy(&output.stderr).contains("workspace.toml"),
            "{invalid}"
        );
        assert!(!home.path().join("core.args").exists());
    }
}

#[test]
fn repository_configuration_produces_a_valid_build_plan() {
    let home = create_workspace();
    let config = include_str!("../../workspace.toml");
    fs::write(home.path().join(CONFIG), config).unwrap();
    let output = run_cli(home.path())
        .args(["build", "--dry-run"])
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let plan = String::from_utf8(output.stdout).unwrap();
    const EXPECTED_BUILD_TYPE: &str = "RelWithDebInfo";
    const EXPECTED_PACKAGE: &str = "file_handling_flatbuffers";
    assert!(plan.contains(EXPECTED_BUILD_TYPE));
    assert!(plan.contains(EXPECTED_PACKAGE));
}

#[test]
fn reports_ros_test_failure_after_running_the_report() {
    let home = create_workspace();
    let ros = home.path().join(ROS);
    fs::create_dir(ros.join("install")).unwrap();
    fs::write(ros.join("install/setup.bash"), "").unwrap();
    let bash = home.path().join("bash");
    fs::write(
        &bash,
        "#!/bin/sh\necho \"$5\" >> \"$HOME/colcon.calls\"\n[ \"$5\" != test ]\n",
    )
    .unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    let output = run_cli(home.path())
        .args(["test", "ros2"])
        .env("PATH", home.path())
        .output()
        .unwrap();
    assert!(!output.status.success());
    const EXPECTED_CALLS: &str = "test\ntest-result\n";
    assert_eq!(
        fs::read_to_string(home.path().join("colcon.calls")).unwrap(),
        EXPECTED_CALLS
    );
}

#[test]
fn workspace_help_lists_workflow_commands() {
    let output = Command::new(env!("CARGO_BIN_EXE_sa"))
        .args(["workspace", "--help"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let help = String::from_utf8(output.stdout).unwrap();
    for command in ["setup", "build", "test", "clean"] {
        assert!(help.contains(command));
    }
}

#[test]
fn passes_ros_package_exclusions_as_separate_arguments() {
    let home = create_workspace();
    const SETTINGS: &str =
        "core.packages = ['logging']\nros2.packages_skip = ['one_ros1', 'two_ros1']\n";
    const EXPECTED: &str = "build\n--packages-skip\none_ros1\ntwo_ros1\n";
    fs::write(home.path().join(CONFIG), SETTINGS).unwrap();
    let bash = home.path().join("bash");
    fs::write(
        &bash,
        "#!/bin/sh\nshift 4\nprintf '%s\\n' \"$@\" > \"$HOME/colcon.args\"\n",
    )
    .unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    let output = run_cli(home.path())
        .args(["build", "ros2"])
        .env("PATH", home.path())
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(
        fs::read_to_string(home.path().join("colcon.args")).unwrap(),
        EXPECTED
    );
}

#[test]
fn rejects_invalid_ros_package_exclusions_before_building() {
    let home = create_workspace();
    for exclusions in ["['one', 'one']", "['../source']"] {
        fs::write(
            home.path().join(CONFIG),
            format!("core.packages = ['logging']\nros2.packages_skip = {exclusions}"),
        )
        .unwrap();
        let output = run_cli(home.path()).arg("build").output().unwrap();
        assert!(!output.status.success());
        assert!(!home.path().join("core.args").exists());
    }
}

#[test]
fn empty_core_selection_skips_core_and_continues_ros_build() {
    let home = create_workspace();
    const SETTINGS: &str = "core.packages = []\nros2.packages_skip = []\n";
    fs::write(home.path().join(CONFIG), SETTINGS).unwrap();
    let bash = home.path().join("bash");
    fs::write(&bash, "#!/bin/sh\necho invoked > \"$HOME/ros.called\"\n").unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    for action in ["build", "test"] {
        let output = run_cli(home.path())
            .args([action, "core"])
            .output()
            .unwrap();
        assert!(output.status.success());
        assert!(!home.path().join("core.args").exists());
    }
    let output = run_cli(home.path())
        .arg("build")
        .env("PATH", home.path())
        .output()
        .unwrap();
    assert!(output.status.success());
    assert!(!home.path().join("core.args").exists());
    assert!(home.path().join("ros.called").exists());
}

#[test]
fn setup_creates_workspaces_and_is_repeatable() {
    let home = create_workspace();
    let root = home.path().join("workspace");
    let ros = root.join("build/ros2_ws");
    fs::remove_dir_all(&ros).unwrap();
    let template = root.join("source/infrastructure/compilation/ros2/colcon_defaults.yaml.in");
    fs::create_dir_all(template.parent().unwrap()).unwrap();
    fs::write(&template, "toolchain: ${CMAKE_TOOLCHAIN_FILE}\n").unwrap();
    let bash = home.path().join("bash");
    fs::write(&bash, "#!/bin/sh\nexit 0\n").unwrap();
    fs::set_permissions(&bash, fs::Permissions::from_mode(0o755)).unwrap();
    let preview = run_cli(home.path())
        .args(["setup", "--dry-run"])
        .output()
        .unwrap();
    assert!(preview.status.success());
    assert!(!ros.exists());
    for _ in 0..2 {
        let result = run_cli(home.path())
            .arg("setup")
            .env("PATH", home.path())
            .env("CMAKE_TOOLCHAIN_FILE", "/test/toolchain")
            .output()
            .unwrap();
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
    }
    assert!(root.join("build/plain_ws/build").is_dir());
    assert!(root.join("build/plain_ws/install").is_dir());
    assert_eq!(
        fs::read_link(ros.join("src/ros")).unwrap(),
        root.join("source/middleware/ros")
    );
    const EXPECTED_DEFAULTS: &str = "toolchain: /test/toolchain\n";
    assert_eq!(
        fs::read_to_string(ros.join("colcon_defaults.yaml")).unwrap(),
        EXPECTED_DEFAULTS
    );
    let bashrc = fs::read_to_string(home.path().join(".bashrc")).unwrap();
    assert_eq!(bashrc.lines().count(), 4);
}
