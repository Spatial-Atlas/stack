//! Check environment reporting through the compiled CLI with controlled shell variables.

use std::{fs, process::Command};
use tempfile::tempdir;

const WORKSPACE_VAR: &str = "SPATIAL_ATLAS_DIR_PATH";

/// Prepare an isolated invocation of the compiled CLI for environment tests.
fn build_env_command() -> Command {
    // Prevent the developer’s shell settings from leaking into the child process.
    let mut command = Command::new(env!("CARGO_BIN_EXE_sa"));
    command
        .args(["host", "info"])
        .env_remove("HOME")
        .env_remove(WORKSPACE_VAR);
    command
}

/// Verify that redirected output preserves the active path even when HOME is absent.
#[test]
fn prints_active_workspace_without_home() {
    // Spaces and apostrophes must survive display without shell quoting.
    const ACTIVE: &str = "/Alice's workspace";
    let output = build_env_command()
        .env(WORKSPACE_VAR, ACTIVE)
        .output()
        .unwrap();
    assert!(output.status.success());
    assert_eq!(
        String::from_utf8(output.stdout).unwrap(),
        format!("Workspace: {ACTIVE}\n")
    );
}

/// Check that both forms of a missing workspace produce guidance and exit successfully.
#[test]
fn warns_for_unset_and_empty_workspace() {
    for value in [None, Some("")] {
        let mut command = build_env_command();
        // None leaves the variable absent, while an empty string explicitly sets it.
        if let Some(value) = value {
            command.env(WORKSPACE_VAR, value);
        }
        let output = command.output().unwrap();
        assert!(output.status.success());
        let text = String::from_utf8(output.stdout).unwrap();
        assert!(text.contains(WORKSPACE_VAR));
        assert!(text.contains("sa host init"));
    }
}

/// Verify that verbose logging cannot substitute a saved path for a missing shell variable.
#[test]
fn ignores_saved_workspace_even_in_verbose_mode() {
    const SAVED: &str = "/saved";
    let home = tempdir().unwrap();
    // A saved configuration alone must not be treated as an active shell environment.
    let file = home.path().join("Spatial-Atlas/env.bash");
    fs::create_dir_all(file.parent().unwrap()).unwrap();
    fs::write(file, format!("export {WORKSPACE_VAR}='{SAVED}'\n")).unwrap();
    // Point HOME at a valid saved export while leaving the active variable unset.
    let output = build_env_command()
        .env("HOME", home.path())
        .arg("--verbose")
        .output()
        .unwrap();
    assert!(output.status.success());
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(!text.contains(SAVED));
    assert!(text.contains("sa host init"));
}
