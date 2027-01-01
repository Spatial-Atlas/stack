# Spatial Atlas CLI

To install `sa` or initialize a workspace, follow the development environment guide.

- [Get the sa command](../doc/development_environment.md#2-get-the-sa-command)
- [Initialize the workspace](../doc/development_environment.md#3-initialize-the-workspace)

`sa init` checks out `stack/` and creates `datasets/` alongside it.
The Dev Container and documentation live in that checkout.

## Inspect the workspace environment

Run `sa env` to print the current shell’s `SPATIAL_ATLAS_DIR_PATH`.
The command does not read saved settings or check whether the directory exists.

## Development commands

Inside the Dev Container, run `sa build`, `sa test` or `sa clean`. Each accepts
`core`, `ros2` or `all` (default). Preview cleanup with `sa clean --dry-run`.
Edit [sa.toml](../sa.toml) to set the shared CMake build type, ordered core
packages, per-workspace job counts and ROS 2 defaults. Preview the generated
colcon YAML with `sa build ros2 --dry-run`.
See [Build and test](../doc/build_and_test.md#run-the-workflow-with-sa) for
installation, prerequisites and the directories removed by cleanup.

## Prerequisites

Complete these steps on the Ubuntu host before running `sa init`, even if you
already have the compiled CLI. Before opening the Dev Container, also review
the [Dev Container host requirements](../doc/development_environment.md#nvidia-container-runtime)
for GPU access and searchable shell history.

### 1. Install Docker Engine

Follow the [Docker Engine installation guide](https://docs.docker.com/engine/install/)
for your platform. On Ubuntu, [set up Docker’s APT repository](https://docs.docker.com/engine/install/ubuntu/#install-using-the-apt-repository)
before installing the packages.

```sh
sudo apt install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo docker run --rm hello-world
```

Before starting the Dev Container, check that `docker info` works as your
regular user. If you get a permission error, review [Docker’s Linux post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/).
Membership in the `docker` group grants root-level privileges.

### 2. Install Git

```sh
sudo apt update
sudo apt install git
git --version
```

`sa init` clones the public repository over HTTPS and checks the public
Dev Container image. Neither step requires a GitHub account or registry login.

## Install Rust on Ubuntu

Run the [official Rust installer](https://rust-lang.org/tools/install/) and
choose the default installation.

```sh
sudo apt update
sudo apt install -y curl build-essential
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
```

By default, rustup configures your shell to load Cargo in future sessions.
Load it in the current terminal and verify that Rust is 1.90 or newer.

```sh
. "$HOME/.cargo/env"
rustc --version
cargo --version
```
