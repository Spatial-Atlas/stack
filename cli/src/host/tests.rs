//! Exercise workspace setup with temporary homes and local Git remotes.

use super::*;
use tempfile::tempdir;

const TRACKED_FILE: &str = "README.md";

/// Run Git without relying on the developer's identity or configuration.
fn run_git(repo_dir: &Path, args: &[&str]) {
    // Clear inherited Git overrides and provide a test identity for fixture commits.
    let status = Command::new("git")
        .current_dir(repo_dir)
        .env_clear()
        .env("GIT_CONFIG_NOSYSTEM", "1")
        .args([
            "-c",
            "user.name=Test",
            "-c",
            "user.email=test@example.invalid",
        ])
        .args(args)
        .status()
        .unwrap();
    assert!(
        status.success(),
        "git {args:?} failed in {}",
        repo_dir.display()
    );
}

/// Give each local remote a real commit so tests exercise the working tree.
fn create_local_remotes(remotes_dir: &Path) -> String {
    for &name in REPOSITORIES {
        let repo_dir = remotes_dir.join(format!("{name}.git"));
        fs::create_dir(&repo_dir).unwrap();
        run_git(&repo_dir, &["init", "--quiet"]);
        fs::write(repo_dir.join(TRACKED_FILE), name).unwrap();
        run_git(&repo_dir, &["add", TRACKED_FILE]);
        run_git(&repo_dir, &["commit", "--quiet", "-m", "Initial commit"]);
    }
    // File URLs exercise cloning without network access or GitHub credentials.
    format!("file://{}", remotes_dir.display())
}

/// An invalid home directory must stop setup before any tools are invoked.
#[test]
fn rejects_relative_home() {
    let error = resolve_home_dir(Some("relative".into())).unwrap_err();
    assert_eq!(error.to_string(), "HOME must be an absolute path");
}

/// Require HOME before choosing where to write shell settings.
#[test]
fn rejects_missing_home() {
    let error = resolve_home_dir(None).unwrap_err();
    assert_eq!(error.to_string(), "HOME is not set");
}

/// Check that the default workspace is rooted in the supplied home directory.
#[test]
fn resolves_workspace_under_home() {
    let home = tempdir().unwrap();
    let workspace_dir = resolve_workspace_dir(home.path(), None).unwrap();
    assert_eq!(workspace_dir, home.path().join(WORKSPACE_NAME));
}

/// A fresh workspace includes every data directory required by the container.
#[test]
fn creates_workspace_directories() {
    let home = tempdir().unwrap();
    let workspace_dir = home.path().join(WORKSPACE_NAME);

    create_directories(&workspace_dir).unwrap();

    // Setup must not recreate the retired web directory.
    assert!(!workspace_dir.join("web").exists());
    for name in WORKSPACE_DIRECTORIES {
        assert!(workspace_dir.join(name).is_dir(), "missing {name}");
    }
}

/// Existing datasets survive repeated setup.
#[test]
fn preserves_existing_data() {
    const DATA: &str = "sample";
    let workspace_dir = tempdir().unwrap();
    create_directories(workspace_dir.path()).unwrap();
    let file = workspace_dir.path().join("datasets/input");
    fs::write(&file, DATA).unwrap();

    create_directories(workspace_dir.path()).unwrap();

    assert_eq!(fs::read_to_string(file).unwrap(), DATA);
}

/// A fresh checkout retrieves the tracked files from every repository.
#[test]
fn clones_required_repositories() {
    let workspace_dir = tempdir().unwrap();
    let local_repos_url = create_local_remotes(workspace_dir.path());

    check_out_repositories(workspace_dir.path(), &local_repos_url).unwrap();

    for &repo_name in REPOSITORIES {
        let file = workspace_dir.path().join(repo_name).join(TRACKED_FILE);
        assert_eq!(fs::read_to_string(file).unwrap(), repo_name);
    }
}

/// Repeating setup reuses every existing checkout.
#[test]
fn reuses_existing_repositories() {
    let workspace_dir = tempdir().unwrap();
    let local_repos_url = create_local_remotes(workspace_dir.path());
    check_out_repositories(workspace_dir.path(), &local_repos_url).unwrap();

    for &repo_name in REPOSITORIES {
        let status = ensure_checkout(workspace_dir.path(), repo_name, &local_repos_url).unwrap();
        assert_eq!(status, Checkout::Existing);
    }
}

/// Local work survives a second checkout.
#[test]
fn preserves_local_changes() {
    const CONTENT: &str = "local edits";
    const REPO: &str = "stack";
    let workspace_dir = tempdir().unwrap();
    let local_repos_url = create_local_remotes(workspace_dir.path());
    ensure_checkout(workspace_dir.path(), REPO, &local_repos_url).unwrap();
    let file = workspace_dir.path().join(REPO).join(TRACKED_FILE);
    fs::write(&file, CONTENT).unwrap();

    let status = ensure_checkout(workspace_dir.path(), REPO, &local_repos_url).unwrap();

    assert_eq!(status, Checkout::Existing);
    assert_eq!(fs::read_to_string(file).unwrap(), CONTENT);
}

/// Old workspace entries may contain user files and must be ignored.
#[test]
fn ignores_retired_workspace_paths() {
    let workspace = tempdir().unwrap();
    let remotes = tempdir().unwrap();
    let remote_url = create_local_remotes(remotes.path());
    let retired = [
        "web",
        "customers",
        "third_party",
        "dev_container",
        "solution_documentation",
    ];
    for name in retired {
        fs::write(workspace.path().join(name), "keep").unwrap();
    }

    prepare_workspace(workspace.path(), &remote_url).unwrap();

    for name in retired {
        assert_eq!(
            fs::read_to_string(workspace.path().join(name)).unwrap(),
            "keep"
        );
    }
}

/// A directory that is not a Git checkout must be left untouched.
#[test]
fn rejects_non_git_directories() {
    const REPO: &str = "stack";
    let workspace_dir = tempdir().unwrap();
    let conflict = workspace_dir.path().join(REPO);
    fs::create_dir(&conflict).unwrap();

    let error = ensure_checkout(workspace_dir.path(), REPO, "file:///unused").unwrap_err();

    assert!(error.to_string().contains("not a Git checkout"));
    assert!(conflict.read_dir().unwrap().next().is_none());
}

/// Existing public HTTPS and SSH checkouts are both reusable without network access.
#[test]
fn accepts_public_github_origins() {
    const REPO: &str = "stack";
    let workspace = tempdir().unwrap();
    let checkout = workspace.path().join(REPO);
    fs::create_dir(&checkout).unwrap();
    run_git(&checkout, &["init", "--quiet"]);
    for origin in [
        "https://github.com/Spatial-Atlas/stack.git",
        "git@github.com:Spatial-Atlas/stack.git",
    ] {
        run_git(&checkout, &["config", "remote.origin.url", origin]);
        assert_eq!(
            ensure_checkout(
                workspace.path(),
                REPO,
                &workspace_utils::build_github_org_https_url()
            )
            .unwrap(),
            Checkout::Existing
        );
    }
}

/// An unrelated checkout must retain its original remote.
#[test]
fn rejects_unexpected_git_origins() {
    const REPO: &str = "stack";
    let workspace_dir = tempdir().unwrap();
    let local_repos_url = create_local_remotes(workspace_dir.path());
    ensure_checkout(workspace_dir.path(), REPO, &local_repos_url).unwrap();
    let config = workspace_dir.path().join(REPO).join(".git/config");
    // Capture the remote configuration to detect mutation on the rejection path.
    let original = fs::read(&config).unwrap();

    let error = ensure_checkout(
        workspace_dir.path(),
        REPO,
        &workspace_utils::build_github_org_https_url(),
    )
    .unwrap_err();

    assert!(error.to_string().contains("as origin"));
    assert_eq!(fs::read(config).unwrap(), original);
}

/// The debug summary groups existing and cloned repositories and omits empty groups.
#[test]
fn groups_repository_details() {
    assert_eq!(
        format_repository_summary(REPOSITORIES, &[]),
        format!("Git repositories\n   Existing: {}", REPOSITORIES.join(", "))
    );
    assert_eq!(
        format_repository_summary(&[], REPOSITORIES),
        format!("Git repositories\n   Cloned: {}", REPOSITORIES.join(", "))
    );
    assert_eq!(
        format_repository_summary(&["stack"], &["dev_container"]),
        "Git repositories\n   Existing: stack\n   Cloned: dev_container"
    );
}

/// A new Bash shell sees the workspace path, including spaces in the home directory.
#[test]
fn exports_workspace_path() {
    let home = tempfile::Builder::new()
        .prefix("test home ")
        .tempdir()
        .unwrap();
    // Shell metacharacters must remain literal when the generated environment is sourced.
    let workspace = home.path().join("Sam's files $(echo unsafe) $HOME");
    configure_bash(home.path(), &workspace).unwrap();

    let output = Command::new("/bin/bash")
        .env_clear()
        .env("HOME", home.path())
        .args([
            "-c",
            &format!(r#"source "$HOME/.bashrc" && /usr/bin/printenv {WORKSPACE_ENV_VAR}"#),
        ])
        .output()
        .unwrap();
    assert!(output.status.success());
    assert!(output.stderr.is_empty());
    assert_eq!(
        String::from_utf8(output.stdout).unwrap().trim(),
        workspace.to_str().unwrap()
    );
}

/// Preserve existing settings even if the last line lacks a newline.
#[test]
fn sources_environment_only_once() {
    let home = tempdir().unwrap();
    let bashrc = home.path().join(".bashrc");
    let source_line = format!(
        "source '{}' # spatial-atlas env",
        home.path().join(WORKSPACE_NAME).join(ENV_FILE).display()
    );
    const ORIGINAL: &str = "export EDITOR=vim";
    fs::write(&bashrc, ORIGINAL).unwrap();

    // Repeat setup to ensure it adds only one managed source line.
    configure_bash(home.path(), &home.path().join(WORKSPACE_NAME)).unwrap();
    configure_bash(home.path(), &home.path().join(WORKSPACE_NAME)).unwrap();

    assert_eq!(
        fs::read_to_string(bashrc).unwrap(),
        format!("{ORIGINAL}\n{source_line}\n")
    );
}

/// Keep user-written exports intact when adding the generated environment file.
#[test]
fn appends_source_without_migrating_inline_exports() {
    let home = tempdir().unwrap();
    let bashrc = home.path().join(".bashrc");
    let source_line = format!(
        "source '{}' # spatial-atlas env",
        home.path().join(ENV_FILE).display()
    );
    let original = format!(r#"export {WORKSPACE_ENV_VAR}="$HOME/{WORKSPACE_NAME}""#);
    fs::write(&bashrc, &original).unwrap();

    configure_bash(home.path(), home.path()).unwrap();
    assert_eq!(
        fs::read_to_string(bashrc).unwrap(),
        format!("{original}\n{source_line}\n")
    );
}

/// Report conflicting settings and consolidate managed source lines.
#[test]
fn reports_duplicates_without_rewriting_bashrc() {
    let home = tempdir().unwrap();
    let bashrc = home.path().join(".bashrc");
    let source_line = format!(
        "source '{}' # spatial-atlas env",
        home.path().join(ENV_FILE).display()
    );
    let contents = format!("{source_line}\n{source_line}\nexport {WORKSPACE_ENV_VAR}=/other\n");
    fs::write(&bashrc, &contents).unwrap();

    // Expect one warning each for repeated sourcing, an inline export and changed settings.
    assert_eq!(find_duplicates(&contents, 2, home.path(), true).len(), 3);
    configure_bash(home.path(), home.path()).unwrap();
    // Consolidation removes duplicate managed lines while preserving the user export.
    assert_eq!(
        fs::read_to_string(bashrc).unwrap(),
        format!("export {WORKSPACE_ENV_VAR}=/other\n{source_line}\n")
    );
}

/// Verify that a previous custom selection does not change the next run’s default.
#[test]
fn uses_default_unless_workspace_is_explicit() {
    let home = tempdir().unwrap();
    let custom = home.path().join("other");
    let selected = resolve_workspace_dir(home.path(), Some(custom.clone())).unwrap();
    assert_eq!(selected, custom);
    configure_bash(home.path(), &selected).unwrap();

    // Simulate a second invocation that omits --workspace.
    let default = home.path().join(WORKSPACE_NAME);
    let selected = resolve_workspace_dir(home.path(), None).unwrap();
    assert_eq!(selected, default);
    configure_bash(home.path(), &selected).unwrap();
    assert_eq!(
        fs::read_to_string(default.join(ENV_FILE)).unwrap(),
        render_bash_environment(&default).unwrap()
    );
    let output = Command::new("/bin/bash")
        .env_clear()
        .env("HOME", home.path())
        .args([
            "-c",
            &format!(r#"source "$HOME/.bashrc" && /usr/bin/printenv {WORKSPACE_ENV_VAR}"#),
        ])
        .output()
        .unwrap();
    assert!(output.status.success());
    assert_eq!(
        String::from_utf8(output.stdout).unwrap().trim(),
        default.to_str().unwrap()
    );
}

/// Reject workspace paths whose meaning depends on the current directory.
#[test]
fn rejects_relative_workspace() {
    let home = tempdir().unwrap();
    assert!(resolve_workspace_dir(home.path(), Some("relative".into())).is_err());
}
