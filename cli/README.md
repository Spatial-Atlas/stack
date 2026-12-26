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


## Uninstallation

Using the script downloaded in the Installation step, run the following command

```sh
sh install-sa.sh --uninstall
```

## Troubleshooting

Installation and removal use the same check for other `sa` executables on `PATH` and in `${CARGO_HOME:-$HOME/.cargo}/bin`. Installation also reports when another executable takes precedence over `~/.local/bin/sa`. If this happens, put `~/.local/bin` first in `PATH` or remove the unwanted installation.

`install.sh --uninstall` removes `~/.local/bin/sa` and warns about remaining executables on `PATH` or in `${CARGO_HOME:-$HOME/.cargo}/bin`. Cargo-managed installations are left in place; remove them with `cargo uninstall sa`.
