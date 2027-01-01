//! Exercise container commands through the compiled CLI with local tool stubs.

use std::{fs, os::unix::fs::PermissionsExt, process::Command};
use tempfile::tempdir;

/// Verify argument forwarding for every container action and propagation of tool failures.
#[test]
fn container_commands_pass_arguments_and_report_failures() {
    let temp = tempdir().unwrap();
    // A path with spaces exposes accidental shell splitting of workspace arguments.
    let workspace = temp.path().join("workspace with spaces");
    let repository = workspace.join("stack");
    let config = repository.join(".devcontainer/devcontainer.json");
    fs::create_dir_all(config.parent().unwrap()).unwrap();
    fs::write(&config, "{}").unwrap();
    let log = temp.path().join("arguments");
    // Record one argument per line and allow a chosen exit status without running containers.
    for tool in ["devcontainer", "docker"] {
        let executable = temp.path().join(tool);
        fs::write(
            &executable,
            "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"$ARG_LOG\"\nexit \"${TOOL_EXIT:-0}\"\n",
        )
        .unwrap();
        fs::set_permissions(executable, fs::Permissions::from_mode(0o755)).unwrap();
    }
    // Each action must select the right tool and preserve argument order and boundaries.
    for (verb, expected) in [
        (
            "start",
            vec![
                "up".to_string(),
                "--config".into(),
                config.display().to_string(),
                "--workspace-folder".into(),
                repository.display().to_string(),
            ],
        ),
        (
            "recreate",
            vec![
                "up".to_string(),
                "--config".into(),
                config.display().to_string(),
                "--workspace-folder".into(),
                repository.display().to_string(),
                "--remove-existing-container".into(),
            ],
        ),
        (
            "shell",
            vec![
                "exec".to_string(),
                "--config".into(),
                config.display().to_string(),
                "--workspace-folder".into(),
                repository.display().to_string(),
                "/bin/bash".into(),
            ],
        ),
        (
            "stop",
            vec!["container".into(), "stop".into(), "dev_container".into()],
        ),
        (
            "remove",
            vec!["container".into(), "rm".into(), "dev_container".into()],
        ),
    ] {
        // Restrict PATH to the stubs so the test cannot invoke the host Docker installation.
        let output = Command::new(env!("CARGO_BIN_EXE_sa"))
            .args(["container", "dev", verb])
            .env("PATH", temp.path())
            .env("SPATIAL_ATLAS_DIR_PATH", &workspace)
            .env("ARG_LOG", &log)
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        assert_eq!(
            fs::read_to_string(&log)
                .unwrap()
                .lines()
                .collect::<Vec<_>>(),
            expected
        );
    }
    // Failures from either external tool must become CLI failures.
    const FAILURE_STATUS: &str = "7";
    for verb in ["stop", "recreate"] {
        let output = Command::new(env!("CARGO_BIN_EXE_sa"))
            .args(["container", "dev", verb])
            .env("PATH", temp.path())
            .env("SPATIAL_ATLAS_DIR_PATH", &workspace)
            .env("ARG_LOG", &log)
            .env("TOOL_EXIT", FAILURE_STATUS)
            .output()
            .unwrap();
        assert!(!output.status.success());
        assert!(
            String::from_utf8_lossy(&output.stderr)
                .contains(&format!("exit status: {FAILURE_STATUS}"))
        );
    }
}

/// Require an initialized workspace before attempting to start a container.
#[test]
fn start_requires_workspace() {
    // Remove inherited workspace configuration to reproduce an uninitialized host.
    let output = Command::new(env!("CARGO_BIN_EXE_sa"))
        .args(["container", "dev", "start"])
        .env_remove("SPATIAL_ATLAS_DIR_PATH")
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("sa host init"));
}

/// Check runtime operations against the Compose file without running Docker.
#[test]
fn runtime_commands_use_selected_compose_service() {
    const SERVICE: &str = "workstation_deployment_amd64";
    const FAILURE_STATUS: &str = "7";
    let temp = tempdir().unwrap();
    let workspace = temp.path().join("workspace with spaces");
    let compose = workspace.join("stack/infrastructure/containers/runtime.compose.yaml");
    fs::create_dir_all(compose.parent().unwrap()).unwrap();
    fs::write(&compose, "services: {}\n").unwrap();
    let log = temp.path().join("arguments");
    let docker = temp.path().join("docker");
    fs::write(
        &docker,
        "#!/bin/sh\nprintf '%s\\n' \"$@\" > \"$ARG_LOG\"\nexit \"${TOOL_EXIT:-0}\"\n",
    )
    .unwrap();
    fs::set_permissions(docker, fs::Permissions::from_mode(0o755)).unwrap();
    for (verb, arguments) in [
        ("pull", vec!["pull", SERVICE]),
        ("start", vec!["up", "--detach", SERVICE]),
        ("shell", vec!["exec", SERVICE, "/bin/bash"]),
        ("stop", vec!["stop", SERVICE]),
        ("remove", vec!["rm", "--force", SERVICE]),
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_sa"))
            .args(["container", "runtime", verb, "--preset", SERVICE])
            .env("PATH", temp.path())
            .env("SPATIAL_ATLAS_DIR_PATH", &workspace)
            .env("ARG_LOG", &log)
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let mut expected = vec![
            "compose".to_string(),
            "--file".into(),
            compose.display().to_string(),
        ];
        expected.extend(arguments.iter().map(|arg| (*arg).to_owned()));
        assert_eq!(
            fs::read_to_string(&log)
                .unwrap()
                .lines()
                .collect::<Vec<_>>(),
            expected
        );
    }
    let output = Command::new(env!("CARGO_BIN_EXE_sa"))
        .args(["container", "runtime", "--preset", SERVICE, "pull"])
        .env("PATH", temp.path())
        .env("SPATIAL_ATLAS_DIR_PATH", &workspace)
        .env("ARG_LOG", &log)
        .env("TOOL_EXIT", FAILURE_STATUS)
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr).contains(&format!("exit status: {FAILURE_STATUS}"))
    );
}

/// Require a preset and a configured workspace before invoking Docker.
#[test]
fn runtime_requires_preset_and_workspace() {
    const SERVICE: &str = "robot_deployment_jetson";
    for args in [
        vec!["container", "runtime", "start"],
        vec!["container", "runtime", "start", "--preset", SERVICE],
    ] {
        let output = Command::new(env!("CARGO_BIN_EXE_sa"))
            .args(args)
            .env_remove("SPATIAL_ATLAS_DIR_PATH")
            .output()
            .unwrap();
        assert!(!output.status.success());
    }
}
