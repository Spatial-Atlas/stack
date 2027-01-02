# Spatial Atlas CLI

For the shortest path to a running development container, follow the [stack quickstart](../quickstart.md). This guide covers installation, host prerequisites, commands, development, and releases.

## Commands

Add `-v` or `--verbose` to any command to print each external command to stderr before it runs, including its arguments and effective working directory. For example, `sa --verbose container dev start` shows the underlying `devcontainer` invocation. The flag can appear before or after subcommands. Commands still execute normally; use workspace `--dry-run` to preview workspace operations without running them. Verbose output also includes tool checks and other diagnostic messages.

### Init the host

Run

```sh
sa host init
```
to set up the Spatial Atlas Workspace. This checks that Git and the Docker CLI run; Docker daemon and image access errors are reported when starting the container. The workspace contains the configuration file `env.bash`. After running `sa host init` open a new Bash terminal or run `source ~/.bashrc` afterward to ensure that the configuration is loaded.

To set up the workspace in a different location, use `sa host init --workspace <path>`.

### Inspect the host configuration

Run

```sh
sa host info
```

to print the current configuration of the Spatial Atlas Workspace.


### Set up, build, test, and clean workspaces

Run `sa workspace` inside the development container to set up, build, test, and clean core and ROS 2 workspaces:

| Command | Behavior |
| --- | --- |
| `sa workspace setup [TARGET]` | Prepare the selected workspaces. |
| `sa workspace build [TARGET]` | Build the selected core or ROS 2 packages. |
| `sa workspace test [TARGET]` | Rebuild and test core packages, or test an existing ROS 2 build. |
| `sa workspace clean [TARGET]` | Remove generated outputs for the selected workspace. |

The target is `core`, `ros2`, or `all`; the default is `all`. Add `--dry-run` to print planned commands or cleanup paths without running them. For `all`, core runs first and a failure stops the ROS 2 operation. Actual ROS 2 operations check the source link and colcon defaults; tests also require an existing ROS 2 installation. Dry runs do not check those ROS prerequisites.

Setup creates the core directories and initializes the ROS 2 workspace. ROS 2 setup generates a colcon defaults file and appends environment settings to `~/.bashrc` each time it runs. Repeated ROS 2 setup appends these settings again. It requires the ROS 2 tools available in the development container.

The repository's [workspace.toml](../../workspace.toml) specifies `[core].packages` in dependency order and `[ros2].packages_skip` for ROS 2 builds. An empty core list skips core; an empty ROS 2 skip list adds no exclusions. Both lists are required, unknown fields are rejected, and package names must be nonempty and unique within each list, using only ASCII letters, digits, underscores, or hyphens.

Core builds remove each selected package's existing build directory before compiling; core tests rebuild with tests enabled. The core build script silently skips package names it cannot find. ROS 2 tests use an existing build, so run `sa workspace build` after core changes before running the combined test. Direct `colcon build` commands do not read the ROS exclusions in `workspace.toml`.

Cleanup removes `build/plain_ws/build` and `build/plain_ws/install` for `core`, or `build/ros2_ws/build`, `build/ros2_ws/install`, and `build/ros2_ws/log` for `ros2`. It preserves source files, workspace roots, the ROS source link, and colcon defaults. It checks selected paths for unexpected files or symbolic links before deleting anything. Preview the operation with `sa workspace clean --dry-run`.

For the workspace layout and a recommended first build, see [Set up the development workspace](../compilation/workspace.md).

### Manage a development container

After `sa host init`, reload `~/.bashrc` and run:

| Command | Description |
| --- | --- |
| `sa container dev start` | Create or start the container. |
| `sa container dev recreate` | Recreate the container and run its setup. |
| `sa container dev shell` | Open a Bash shell in the running container. |
| `sa container dev stop` | Stop the container. |
| `sa container dev remove` | Remove the stopped container. |

Recreating the container discards changes stored inside it. Bind-mounted host files remain in place, and the post-create setup runs again.

### Manage a runtime container

After `sa host init`, reload `~/.bashrc` and choose a preset from the [container presets](../software-stack.md#runtime-container-presets). Each command requires a preset:

| Command | Description |
| --- | --- |
| `sa container runtime pull --preset <PRESET>` | Pull the preset's image without changing a running container. |
| `sa container runtime start --preset <PRESET>` | Create or start the container in the background. |
| `sa container runtime shell --preset <PRESET>` | Open a Bash shell in the running container. |
| `sa container runtime stop --preset <PRESET>` | Stop the container. |
| `sa container runtime remove --preset <PRESET>` | Remove the stopped container without a confirmation prompt. |

| Option | Description |
| --- | --- |
| `--preset <PRESET>` | Required. Selects a service from the runtime Compose configuration. It can appear before or after the command. |
| `-v`, `--verbose` | Print executed commands and enable verbose CLI output. |
| `-h`, `--help` | Show help for the selected command. |

For example, start a workstation container and open a shell with:

```sh
sa container runtime start --preset workstation_deployment_amd64
sa container runtime shell --preset workstation_deployment_amd64
```

Removing a container discards changes in its writable layer; bind-mounted host files remain in place. Pulling an image does not change an already running container.

### Host maintenance and debugging

Run these commands on the host when needed.

#### Pruning Docker artifacts

Docker pruning affects unused resources across Docker, including those belonging to other projects.

To prune unused containers, images, volumes and build cache:

```sh
docker container prune
docker image prune --all
docker volume prune --all
docker builder prune --all
docker system prune --all
```

Alternatively, prune volumes, containers and images with confirmation:

```sh
docker volume prune
docker container prune
docker image prune
```

#### Enable profiling

To allow profiling and debugging in the development container, change these host-wide kernel settings:

```sh
sudo sysctl -w kernel.yama.ptrace_scope=0
sudo sysctl -w kernel.perf_event_paranoid=1
sudo sysctl -w kernel.kptr_restrict=0
```

#### Enable the collection of coredumps

To enable core dumps, create the destination and configure the host:

```sh
sudo mkdir -p /var/lib/coredumps
sudo sysctl -w kernel.core_pattern=/var/lib/coredumps/core.%e.%p.%t
sudo sysctl -w fs.suid_dumpable=1
```

These `sysctl` settings last until reboot unless configured persistently. They change host security settings; core dumps may contain sensitive process data.

## Installation

On Linux x86-64 or ARM64, install a published CLI release:

```sh
curl -fsSL https://github.com/Spatial-Atlas/stack/raw/refs/heads/main/cli/install.sh -o install-sa.sh
sh install-sa.sh
```

The installer downloads the repository’s latest GitHub Release and puts `sa` in `~/.local/bin`. The binaries are built on Ubuntu 22.04. Compatibility with other Linux distributions depends on their system libraries and has not yet been verified.

### Additional tools

Complete these steps on the Ubuntu host before using `sa host init` or `sa container`. Skip installation steps for tools already installed and working.

#### 1. Install Docker Engine

We suggest following [Docker’s official Ubuntu instructions](https://docs.docker.com/engine/install/ubuntu/#install-using-the-apt-repository), available below.

Configure Docker’s official Apt repository:

```sh
sudo apt update
sudo apt install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

sudo tee /etc/apt/sources.list.d/docker.sources <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF

sudo apt update
sudo apt install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

Check that Docker is running:

```sh
sudo systemctl status docker
```

If it is not running, start it with `sudo systemctl start docker`. Verify the installation:

```sh
sudo docker run hello-world
```

Allow your regular user to run Docker using the [official post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/). Membership in the `docker` group grants root-level privileges.

```sh
sudo groupadd docker
```

Skip group creation if the `docker` group already exists. Add your user:

```sh
sudo usermod -aG docker $USER
```

Log out and log back in to apply the group change, or activate it in a new shell now:

```sh
newgrp docker
```

Verify access without `sudo`:

```sh
docker run hello-world
```

#### 2. Install the NVIDIA Container Toolkit

The development container requires an NVIDIA GPU and the `nvidia` Docker runtime (`--runtime=nvidia --gpus=all`). Install the host NVIDIA driver following NVIDIA’s [driver prerequisites](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html#prerequisites), then check it:

```sh
nvidia-smi
```

Follow NVIDIA’s official [Ubuntu/Debian installation instructions](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html#with-apt-ubuntu-debian) to install the toolkit:

```sh
sudo apt-get update && sudo apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    gnupg2

curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
    && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
export NVIDIA_CONTAINER_TOOLKIT_VERSION=1.20.3-1
sudo apt-get install -y \
    nvidia-container-toolkit=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    nvidia-container-toolkit-base=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    libnvidia-container-tools=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    libnvidia-container1=${NVIDIA_CONTAINER_TOOLKIT_VERSION}
```

The version above matches NVIDIA’s guide at the time of writing. [Configure Docker](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html#configuring-docker) to use the runtime, then restart Docker; this can interrupt running containers:

```sh
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Verify GPU access using NVIDIA’s [sample workload](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/sample-workload.html):

```sh
sudo docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi
```

#### 3. Install Git

Following [Git’s official Linux installation instructions](https://git-scm.com/install/linux.html), install the Ubuntu package:

```sh
sudo apt update
sudo apt install git
git --version
```

`sa host init` clones the public repository over HTTPS. Existing checkouts with either the HTTPS or SSH origin are accepted.

#### 4. Install the Dev Container CLI

Use the installer from the [official Dev Container CLI repository](https://github.com/devcontainers/cli#install-script). It supports Linux x86-64 and ARM64 and bundles Node.js, so a separate Node.js installation is unnecessary.

Download the script, review it, then run it as your regular user:

```sh
curl -fsSL https://raw.githubusercontent.com/devcontainers/cli/main/scripts/install.sh -o install-devcontainer.sh
sh install-devcontainer.sh
echo 'export PATH="$HOME/.devcontainers/bin:$PATH"' >> ~/.bashrc
source ~/.bashrc
devcontainer --version
```

## Uninstallation

Using the script downloaded in the Installation step, run the following command

```sh
sh install-sa.sh --uninstall
```

## Troubleshooting

Installation and removal use the same check for other `sa` executables on `PATH` and in `${CARGO_HOME:-$HOME/.cargo}/bin`. Installation also reports when another executable takes precedence over `~/.local/bin/sa`. If this happens, put `~/.local/bin` first in `PATH` or remove the unwanted installation.

`install.sh --uninstall` removes `~/.local/bin/sa` and warns about remaining executables on `PATH` or in `${CARGO_HOME:-$HOME/.cargo}/bin`. Cargo-managed installations are left in place; remove them with `cargo uninstall sa`.

## Development

### Install Rust tooling

On a host without Rust, run the [official Rust installer](https://rust-lang.org/tools/install/) and choose the default installation.

`rustup` configures your shell to load Cargo (the Rust package manager) in future sessions.

### Building and testing

From the repository root, enter the CLI directory:

```sh
cd cli
```

Build the debug binary at `target/debug/sa`, or build an optimized release binary at `target/release/sa`:

```sh
cargo build --locked
cargo build --release --locked
```

Run the CLI directly during development, or run its tests:

```sh
cargo run -- env
cargo test --locked
```

Format the code, check formatting without changing files, and run Clippy on all targets with warnings treated as errors:

```sh
cargo fmt
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
```

If the formatting or Clippy commands are unavailable, install their components with `rustup component add rustfmt clippy`.

### Installing and uninstalling from source

Install the CLI with

```sh
cargo install --path .
```

Uninstall it with

```sh
cargo uninstall sa
```

### Releasing new versions

Before releasing, update `version` in `cli/Cargo.toml`. Cargo also records the CLI package version in `cli/Cargo.lock`, so refresh the lockfile after every version bump. From the `cli/` directory, run:

```sh
cargo +1.90.0 check --offline
cargo +1.90.0 test --locked
cargo +1.90.0 build --locked --release
```

The first command updates the lockfile using locally cached dependencies. If dependencies are missing from the cache, rerun it without `--offline`. Review the lockfile diff and include both `cli/Cargo.toml` and `cli/Cargo.lock` in the version bump commit.

The release workflow uses Rust 1.90.0 and `--locked`, which rejects changes to the lockfile. Even a package version bump without dependency changes requires a lockfile update; otherwise, CI fails with “the lock file needs to be updated but --locked was passed”. Keep `--locked` enabled in CI.

To publish a CLI release, run **Release CLI** manually from GitHub Actions and select the branch to release. The workflow reads the version from that commit’s `cli/Cargo.toml`, tests and builds both architectures, and creates a matching `sa-v<version>` tag and GitHub Release. It fails if the tag already exists.
