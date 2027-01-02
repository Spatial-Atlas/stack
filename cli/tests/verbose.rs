//! Check command tracing through a harmless stand-in for ROS.
use std::{fs, os::unix::fs::PermissionsExt, process::Command};
use tempfile::tempdir;

#[test]
fn verbose_prints_commands_and_preserves_execution() {
    const OUTPUT_PATH: &str = "bag with spaces";
    const TRACE: &str = "Running";
    const TOOL_OUTPUT: &str = "recording started";
    let temp = tempdir().unwrap();
    let tool = temp.path().join("ros2");
    let expected_directory = format!("working directory: {}", temp.path().display());
    fs::write(
        &tool,
        "#!/bin/sh\nprintf 'recording started\\n'\nexit \"${TOOL_EXIT:-0}\"\n",
    )
    .unwrap();
    fs::set_permissions(&tool, fs::Permissions::from_mode(0o755)).unwrap();

    for flag in [None, Some("-v"), Some("--verbose")] {
        for exit in ["0", "7"] {
            let mut command = Command::new(env!("CARGO_BIN_EXE_sa"));
            command.args(["record", "--output", OUTPUT_PATH]);
            if let Some(flag) = flag {
                command.arg(flag);
            }
            let output = command
                .current_dir(temp.path())
                .env("PATH", temp.path())
                .env("TOOL_EXIT", exit)
                .output()
                .unwrap();
            let stderr = String::from_utf8_lossy(&output.stderr);
            assert_eq!(output.status.success(), exit == "0");
            assert!(String::from_utf8_lossy(&output.stdout).contains(TOOL_OUTPUT));
            assert_eq!(stderr.contains(TRACE), flag.is_some());
            if flag.is_some() {
                assert!(stderr.contains(&expected_directory));
                assert!(stderr.contains("ros2"));
                assert!(stderr.contains(OUTPUT_PATH));
                assert!(stderr.contains("/tf_static"));
            }
        }
    }
}
