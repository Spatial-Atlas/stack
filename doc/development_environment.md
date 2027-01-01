# Set up your Spatial Atlas development environment

By the end of this guide you'll have the code on your Ubuntu computer and a
terminal where you can build it. You'll use two environments along the way.

- **Host** means your computer. Run `sa init` here to collect the code, container
  configuration and product documentation in one folder called the **workspace**.
- **Dev Container** is where you compile and test. Docker starts it from an
  **image**, a packaged environment with the team's compiler, build tools and
  ROS 2 (the robotics software framework).

```mermaid
flowchart LR
    subgraph Host["Ubuntu host"]
        A["sa init"] --> B["Prepare workspace"]
        B --> H["Reload Bash and check sa env"]
        H --> C{"How do you work?"}
        C --> D["VS Code"]
        C --> E["Terminal"]
    end
    subgraph Docker["Dev Container"]
        D --> F["Open a shell"]
        E --> F
        F --> G["Build and test"]
    end
```

Docker shares host folders with the container through **bind mounts**.
For example, editing `source/README.md` in the container updates
`monorepo/README.md` on the host. Both paths point to the same file.

Already set up? [Open the container](#4-open-the-container), look up
[workspace paths](#workspace-folders) or find a [shell shortcut](#cli-and-shell-shortcuts).

## 1. Prepare your host

Open a terminal on your Ubuntu computer using your usual account. The commands
in this guide use Bash. If you use another shell, type `bash` in that terminal.

### Before running `sa init`

Install Git and the OpenSSH client, then connect your SSH key to your GitHub
account so `sa init` can clone the private repositories. Install Docker Engine
and sign in to `ghcr.io` so `sa init` can verify access to the development
image. Follow the [host setup instructions](../cli/README.md#prerequisites).

### NVIDIA container runtime

The current x86-64 Dev Container requires an NVIDIA GPU, the
[NVIDIA driver](https://ubuntu.com/server/docs/how-to/graphics/install-nvidia-drivers/)
and the [NVIDIA Container Toolkit for Docker](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

### Optional shell tools

- [fzf installation](https://github.com/junegunn/fzf#installation)
- [loki-shell installation](https://github.com/slim-bean/loki-shell#step-2-install-loki-shell)

### Check your host

| Run on the host | What to look for |
| --- | --- |
| `git --version` and `ssh -V` | Git and OpenSSH print their versions. |
| `ssh -T git@github.com` | GitHub greets your account. The message about no shell access is expected. |
| `docker info` | Server details appear without sudo. Look for `nvidia` under Runtimes. |
| `nvidia-smi` | Your GPU and driver are listed. |

Your account needs access to [all three repositories and the image](#repositories-and-registries).
If GitHub recognizes you but denies access, check your organization permissions.

## 2. Get the sa command

`sa` is the Spatial Atlas command-line tool. Check whether it's installed.

```bash
sa init --help
sa env --help
```

If both commands work and `sa init` lists `--workspace`, [continue to step 3](#3-initialize-the-workspace).
Otherwise, build the tool from the code repository (`monorepo`).

1. [Install Rust 1.90+ and Cargo](../cli/README.md#install-rust-on-ubuntu)
   on the host. You only need them here to build `sa`.
2. If you already have the monorepo, use its `cli/` folder and skip the clone.
   For a fresh checkout, run the following. If you want a custom workspace,
   replace `$HOME/SpatialAtlas` in both blocks with your chosen directory.

```bash
mkdir -p "$HOME/SpatialAtlas"
git clone git@github.com:Spatial-Atlas/monorepo.git "$HOME/SpatialAtlas/monorepo"
```

From the checkout, test and install the tool. Cargo is Rust's build and
package manager.

```bash
cd "$HOME/SpatialAtlas/monorepo/cli"
cargo test --locked
cargo install --locked --path .
sa init --help
sa env --help
```

If Bash still can't find `sa` after a default Rust installation, run
`source "$HOME/.cargo/env"` and try the help command again.

## 3. Initialize the workspace

Run **one** of these commands from any host directory. The workspace is the
parent of `monorepo/`. Setup reuses matching checkouts there and preserves local
edits. A checkout elsewhere stays in place and setup clones another copy.

**Default** — creates or reuses `~/SpatialAtlas`.

```bash
sa init
```

**Custom** — supply the full absolute path on every run. Plain `sa init`
always selects the default again.

```bash
sa init --workspace /mnt/work/SpatialAtlas
```

Here's what happens before you see **Workspace ready at …**.

1. The tool checks for Git and Docker, creates missing data folders and
   clones any missing repositories.
2. Docker checks access to the image metadata. The first container launch
   downloads the image layers and starts the container.
3. The tool writes `~/.config/spatial-atlas/env.bash` and adds a line to
   `~/.bashrc` if needed. Bash will load the workspace path and run the
   shortcuts from `dev_container/cli_shortcuts.bash`. Use a trusted checkout.

If setup stops, [fix the reported problem](#troubleshooting) and rerun the
same command. Add `-v` to see which repositories it found or cloned.

### Check the active workspace

`sa init` cannot change the environment of the shell that launched it.
Open a new Bash terminal or run `source ~/.bashrc` in the current one.
Then check which workspace this terminal will pass to the Dev Container.

```bash
sa env
```

For the custom path above, expect `Workspace: /mnt/work/SpatialAtlas`.
The **Workspace** path should match the **Workspace ready at …** message from
`sa init`. If you see a different path or an unset variable warning, check the
[Bash settings](#workspace-path-on-the-host) before continuing.

Once the path matches, check the contents separately.

```bash
ls "$SPATIAL_ATLAS_DIR_PATH"
```

Look for the [seven workspace folders](#workspace-folders). Additional files are fine.

## 4. Open the container

Before the first launch, review the [additional host mounts](#additional-host-mounts).
Then choose how to connect.

### VS Code

Follow [Open the workspace](vscode_dev_container.md#open-the-workspace)
and open a terminal in the connected window.

### Terminal

[Dev Container CLI installation](https://github.com/devcontainers/cli#try-it-out)

In the host Bash terminal from step 3, start the container and open Bash inside it.

```bash
start_dev_container
log_into_dev_container
```

## 5. Verify the container

Run these commands **inside the container**. If VS Code opened Zsh, run
`bash` first so you can use the build instructions that follow.

```bash
whoami
cd "$HOME/workspace"
pwd
ls source/cli/Cargo.toml source/sa.toml build/ros2_ws/src/ros/
```

Expect `sa-user` and `/home/sa-user/workspace`. Check that the CLI manifest,
workspace configuration and ROS 2 package sources are visible.

You're ready to [build and test](build_and_test.md). For future sessions,
repeat [step 4](#4-open-the-container) from a new host Bash terminal.
In the terminal workflow, use `exit` to leave the container shell and
`stop_dev_container` on the host to stop it.

## Workspace reference

[Folders](#workspace-folders) · [Host mounts](#additional-host-mounts) ·
[Environment](#workspace-path-on-the-host) · [Commands](#cli-and-shell-shortcuts) ·
[Configuration](#container-and-build-configuration) · [Tools](#tools) ·
[Repositories](#repositories-and-registries)

### Workspace folders

On your Ubuntu computer (the **host**), the workspace contains three Git
repositories and four data folders. The examples use the default location.

```text
~/SpatialAtlas/
├── monorepo/                 Application source code and build scripts
├── dev_container/            Development environment configuration
├── solution_documentation/   Product guides and quickstarts
├── customers/                Customer-specific files
├── datasets/                 Input data
├── third_party/              External libraries
└── web/                      Web source files
```

The four data folders start empty. Keep large datasets and customer files
outside the Git repositories.

#### Inside the container

The container runs as `sa-user`. Its working directory is
`/home/sa-user/workspace`, which maps to `~/SpatialAtlas/dev_container` on the
host. Docker mounts the other folders beneath it.

```text
/home/sa-user/workspace/
├── .devcontainer/    Container configuration
├── source/           monorepo/
├── documentation/    solution_documentation/
├── customers/        customers/
├── datasets/         datasets/
├── third_party/      third_party/
├── web/              web/
└── build/            Build output
    ├── plain_ws/     Core C++ libraries
    └── ros2_ws/      ROS 2 packages
```

The container setup scripts create the two build workspaces. Their output
persists on the host in `~/SpatialAtlas/dev_container/build/`.

#### Additional host mounts

The current configuration also shares `~/.codex`, `~/.loki-shell`,
`/var/lib/coredumps`, `/tmp/.X11-unix`, `/dev/dri` and `/etc/localtime`.
Docker expects each mount source to exist on the host. `sa init` leaves these
paths untouched.

The optional shell integration sends command history to Loki at
`http://localhost:4100`. If you skip it, remove the `~/.loki-shell` mount
from `dev_container/.devcontainer/devcontainer.json` and the `LOKI_URL` and
`LOKI_SHELL_VARS_LINE` setup from `dev_container/.devcontainer/scripts/post_create.sh`
before creating the container.

### Workspace path on the host

After verifying registry access, `sa init` writes the selected path to
`~/.config/spatial-atlas/env.bash`. It replaces that file when its contents
differ, so keep personal shell settings elsewhere. The file exports
`SPATIAL_ATLAS_DIR_PATH` and loads the selected checkout's
`dev_container/cli_shortcuts.bash` if readable.

The CLI adds one line to `~/.bashrc` so new interactive Bash sessions load
the file automatically. It skips this step if the line already exists.

```bash
source "$HOME/.config/spatial-atlas/env.bash"
```

`sa env` reads only the exported `SPATIAL_ATLAS_DIR_PATH`. It does not read
`env.bash`, compare paths or check that the directory exists.

If the variable is unset or empty, `sa env` prints a warning and exits
successfully. In scripts, check the path directly with
`test -n "$SPATIAL_ATLAS_DIR_PATH" && test -d "$SPATIAL_ATLAS_DIR_PATH"` before using it.

`devcontainer.json` uses the variable to locate all six mounts. For example,
`${localEnv:SPATIAL_ATLAS_DIR_PATH}/monorepo` becomes
`/mnt/work/SpatialAtlas/monorepo` on the host and appears as `source/` inside the container.

If you switch paths, `sa init` updates `env.bash` and leaves the previous
workspace in place. It warns if the active path or generated file differs,
or if `~/.bashrc` sets the variable directly or loads the file multiple times.
Review any duplicates yourself. The CLI only appends to `~/.bashrc`.

### CLI and shell shortcuts

Run these commands in Bash on the host. [Load the workspace path](#check-the-active-workspace) before using the container shortcuts.

| Command | What it does |
| --- | --- |
| `sa init` | Creates missing directories, checks out repositories and verifies registry access. Preserves existing checkouts and local edits. |
| `sa init --workspace /mnt/work/SpatialAtlas` | Uses a custom workspace for this run and updates `env.bash`. |
| `sa init -v` | Also lists existing and newly cloned repositories. |
| `sa env` | Shows the active workspace in the current shell. |
| `start_dev_container` | Calls `devcontainer up` to create or start the container. |
| `log_into_dev_container` | Calls `devcontainer exec` to open Bash inside the running container. |
| `stop_dev_container` | Calls Docker to stop the container. |

### Container and build configuration

| File | What it controls |
| --- | --- |
| `dev_container/.devcontainer/devcontainer.json` | Mounts, GPU access, environment variables, container user and VS Code extensions. |
| `dev_container/.devcontainer/Dockerfile` | Base image and additional tools installed when building the container. |
| `dev_container/.devcontainer/scripts/post_create.sh` | Workspace setup after container creation. |
| [toolchain.cmake](../infrastructure/compilation/cpp/toolchain.cmake) | CMake toolchain for the C++ builds. |
| [sa.toml](../sa.toml) | Package selection, build type, job counts and [generated colcon defaults](build_and_test.md#generated-ros-2-defaults). |
| [colcon_defaults.yaml.in](../infrastructure/compilation/ros2/colcon_defaults.yaml.in) | Initial defaults for container setup, CI and image builds. The CLI refreshes the workspace YAML from `sa.toml` when building or testing ROS 2. |

#### CLI configuration

The CLI compiles its defaults into the executable. Reinstall `sa` after changing them.
[config.rs](../cli/src/config.rs) defines the workspace name, directories,
GitHub organization, repositories and development image. If you change the
base image, update both `config.rs` and the Dockerfile so `sa init` checks
access to the image Docker will use.

### Tools

| Where | Tools | Purpose |
| --- | --- | --- |
| Host | Git and OpenSSH | Clone and access private repositories. |
| Host | Docker Engine and Docker CLI | Check image access, build the image and run the container. |
| Host | NVIDIA GPU, driver and [NVIDIA Container Toolkit](#nvidia-container-runtime) | Provide the NVIDIA runtime and GPU access requested by the Dev Container. |
| Host | [loki-shell and fzf](#optional-shell-tools) | Search shell history with Ctrl+R (optional). |
| Host | VS Code with Dev Containers **or** the Dev Container CLI | Open the workspace from the editor or terminal. |
| Container | Clang, CMake and Ninja | Compile C++20 packages. |
| Container | ROS 2 Jazzy and colcon | Build and test the ROS 2 workspace. |

### Repositories and registries

| Source | What comes from it |
| --- | --- |
| [Spatial-Atlas/monorepo](https://github.com/Spatial-Atlas/monorepo) | Libraries, systems, middleware, build scripts and the Rust CLI. |
| [Spatial-Atlas/dev_container](https://github.com/Spatial-Atlas/dev_container) | Container configuration, setup scripts and host shell shortcuts. |
| [Spatial-Atlas/solution_documentation](https://github.com/Spatial-Atlas/solution_documentation) | Product documentation and quickstarts. |
| GitHub Container Registry (`ghcr.io`) | Base image `ghcr.io/spatial-atlas/devel/solution-ros2-x86:latest` and Dev Container Features for Git and common utilities. |
| [junegunn/fzf](https://github.com/junegunn/fzf) | Fuzzy finder installed by the Dockerfile. |

GitHub SSH access lets you clone the repositories. Docker uses a separate
registry login to pull the private image. See [host prerequisites](../cli/README.md#prerequisites)
for both.

## Troubleshooting

| Symptom | What to do on the host |
| --- | --- |
| Cannot clone a repository | Repeat the SSH check in step 1 and verify access to the named repository. |
| Unexpected folder or Git origin | Inspect the named directory and its `git remote -v` output. Choose a different workspace to keep unrelated files intact. |
| Image manifest denied | Repeat the [registry login](../cli/README.md#3-sign-in-to-the-github-container-registry) as the same user, then retry setup. |
| Wrong workspace or missing shortcuts | Check [Bash settings](#workspace-path-on-the-host) for conflicting assignments and confirm the shortcuts file is readable. |
| Container won't start or files are missing | Check the [launch troubleshooting table](vscode_dev_container.md#troubleshooting) and the container creation log. |
