use std::{fs, os::unix::fs::PermissionsExt, process::Command};
use tempfile::tempdir;

#[test]
fn container_commands_pass_arguments_and_report_failures() {
    let temp = tempdir().unwrap();
    let workspace = temp.path().join("workspace with spaces");
    let repository = workspace.join("stack");
    let config = repository.join(".devcontainer/devcontainer.json");
    fs::create_dir_all(config.parent().unwrap()).unwrap();
    fs::write(&config, "{}").unwrap();
    let log = temp.path().join("arguments");
    for tool in ["devcontainer", "docker"] {
        let executable = temp.path().join(tool);
        fs::write(&executable, "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"$ARG_LOG\"\nexit \"${TOOL_EXIT:-0}\"\n").unwrap();
        fs::set_permissions(executable, fs::Permissions::from_mode(0o755)).unwrap();
    }
    for (verb, expected) in [
        ("start", vec!["up".to_string(), "--config".into(), config.display().to_string(), "--workspace-folder".into(), repository.display().to_string()]),
        ("shell", vec!["exec".to_string(), "--config".into(), config.display().to_string(), "--workspace-folder".into(), repository.display().to_string(), "/bin/bash".into()]),
        ("stop", vec!["container".into(), "stop".into(), "dev_container".into()]),
        ("remove", vec!["container".into(), "rm".into(), "dev_container".into()]),
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_sa"))
            .args(["container", verb]).env("PATH", temp.path())
            .env("SPATIAL_ATLAS_DIR_PATH", &workspace).env("ARG_LOG", &log)
            .output().unwrap();
        assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
        assert_eq!(fs::read_to_string(&log).unwrap().lines().collect::<Vec<_>>(), expected);
    }
    let output = Command::new(env!("CARGO_BIN_EXE_sa"))
        .args(["container", "stop"]).env("PATH", temp.path())
        .env("ARG_LOG", &log).env("TOOL_EXIT", "7").output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("exit status: 7"));
}

#[test]
fn start_requires_workspace() {
    let output = Command::new(env!("CARGO_BIN_EXE_sa"))
        .args(["container", "start"]).env_remove("SPATIAL_ATLAS_DIR_PATH")
        .output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("sa init"));
}
