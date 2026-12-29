# Spatial Atlas CLI

## Installation

On Linux x86-64 or ARM64, install a published CLI release:

```sh
curl -fsSL https://github.com/Spatial-Atlas/stack/raw/refs/heads/main/cli/install.sh -o install-sa.sh
sh install-sa.sh
```

The installer downloads the repository’s latest GitHub Release and puts `sa` in `~/.local/bin`. The binaries are built on Ubuntu 22.04. Compatibility with other Linux distributions depends on their system libraries and has not yet been verified.

### Additional tools

Complete these steps on the Ubuntu host before running the Spatial Atlas CLI, even if you have already installed it.

#### 1. Install Docker Engine

Follow the [Docker Engine installation guide](https://docs.docker.com/engine/install/)
for your platform.

Then, check that `docker info` works as your regular user. If you get a permission error, review [Docker’s Linux post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/). Membership in the `docker` group grants root-level privileges.

#### 2. Install Git

`sa init` clones the public repository over HTTPS. Existing checkouts with either the HTTPS or SSH origin are accepted.

```sh
sudo apt install git
git --version
```

#### 3. Install the Dev Container CLI

Install the [Dev Container CLI](https://github.com/devcontainers/cli#installation) on the host to use the container commands.

## Commands

### Init the development environment

Run

```sh
sa init
```
to set up the Spatial Atlas Workspace. The workspace contains the configuration file `env.bash`. After running `sa init` open a new Bash terminal or run `source ~/.bashrc` afterward to ensure that the configuration is loaded.

To set up the workspace in a different location, use `sa init --workspace <path>`.

### Inspect the workspace configuration

Run

```sh
sa env
```

to print the current configuration of the Spatial Atlas Workspace.


### Manage the development container

After `sa init`, reload `~/.bashrc` and run:

```sh
sa container start   # Create or start the container
sa container shell   # Open a Bash shell in the running container
sa container stop
sa container remove  # Remove the stopped container
```

### Host maintenance and debugging

Run these commands on the host when needed. Docker pruning affects unused resources across Docker, including those belonging to other projects.

To prune unused containers, images, volumes and build cache without prompts:

```sh
docker container prune --force
docker image prune --all --force
docker volume prune --force
docker builder prune --all --force
docker system prune --all --force
```

Alternatively, prune volumes, containers and images with confirmation:

```sh
docker volume prune
docker container prune
docker image prune
```

To allow profiling and debugging in the development container, change these host-wide kernel settings:

```sh
sudo sysctl -w kernel.yama.ptrace_scope=0
sudo sysctl -w kernel.perf_event_paranoid=1
sudo sysctl -w kernel.kptr_restrict=0
```

To enable core dumps, create the destination and configure the host:

```sh
sudo mkdir -p /var/lib/coredumps
sudo sysctl -w kernel.core_pattern=/var/lib/coredumps/core.%e.%p.%t
sudo sysctl -w fs.suid_dumpable=1
```

These `sysctl` settings last until reboot unless configured persistently. They change host security settings; core dumps may contain sensitive process data.

## Uninstallation

Using the script downloaded in the Installation step, run the following command

```sh
sh install-sa.sh --uninstall
```

## Troubleshooting

Installation and removal use the same check for other `sa` executables on `PATH` and in `${CARGO_HOME:-$HOME/.cargo}/bin`. Installation also reports when another executable takes precedence over `~/.local/bin/sa`. If this happens, put `~/.local/bin` first in `PATH` or remove the unwanted installation.

`install.sh --uninstall` removes `~/.local/bin/sa` and warns about remaining executables on `PATH` or in `${CARGO_HOME:-$HOME/.cargo}/bin`. Cargo-managed installations are left in place; remove them with `cargo uninstall sa`.
