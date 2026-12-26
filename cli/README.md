# Spatial Atlas CLI

Install the CLI with `cargo install --path cli` from the repository root. 

## Init the development environment

Run `sa init` to clone the public stack into `~/Spatial-Atlas/stack` and create `~/Spatial-Atlas/datasets`. Use `sa init --workspace /absolute/path` to choose another workspace. The selected workspace contains the configuration file `env.bash`; open a new Bash terminal or run `source ~/.bashrc` afterward to ensure that the configuration is loaded

## Inspect the workspace environment

Run `sa env` to print the current shell’s `SPATIAL_ATLAS_DIR_PATH`.
The command does not read saved settings or check whether the directory exists.

## Pre-requisites

Complete these steps on the Ubuntu host before running `sa init`, even if you
already have the compiled CLI. The Dev Container may have additional host requirements, including GPU runtime support.

### 1. Install Docker Engine

Follow the [Docker Engine installation guide](https://docs.docker.com/engine/install/)
for your platform.

Then, check that `docker info` works as your regular user. If you get a permission error, review [Docker’s Linux post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/). Membership in the `docker` group grants root-level privileges.

### 2. Install Git

`sa init` clones the public repository over HTTPS. Existing checkouts with either the HTTPS or SSH origin are accepted.

```sh
sudo apt install git
git --version
```

## 3. Install Rust on Ubuntu

Run the [official Rust installer](https://rust-lang.org/tools/install/) and
choose the default installation.

By default, rustup configures your shell to load Cargo in future sessions.
Load it in the current terminal and verify that Rust is 1.90 or newer.

```sh
. "$HOME/.cargo/env"
rustc --version
cargo --version
```
