# Spatial Atlas CLI

To install `sa` or initialize a workspace, follow the development environment guide.

- [Get the sa command](../doc/development_environment.md#2-get-the-sa-command)
- [Initialize the workspace](../doc/development_environment.md#3-initialize-the-workspace)

`sa init` checks out the monorepo and creates `datasets/` alongside it.
The Dev Container and documentation live in the monorepo.

## Inspect the workspace environment

Run `sa env` to print the current shell’s `SPATIAL_ATLAS_DIR_PATH`.
The command does not read saved settings or check whether the directory exists.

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

### 2. Install Git and OpenSSH and connect to GitHub

`sa init` uses Git over SSH to clone private repositories. Install the OpenSSH
client on the host. You can skip this installation if both tools are available.

```sh
sudo apt update
sudo apt install git openssh-client
git --version
ssh -V
```

If you already have a working [GitHub SSH key](https://docs.github.com/en/authentication/connecting-to-github-with-ssh),
skip to the connection test. Otherwise, replace the example email with your
GitHub email. Choose a passphrase and avoid overwriting an existing key.

```sh
ssh-keygen -t ed25519 -C "your_email@example.com"
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519
cat ~/.ssh/id_ed25519.pub
```

These commands assume the default filename. Copy only the **public key**
printed by `cat`. In [GitHub SSH settings](https://github.com/settings/keys),
select **New SSH key**, enter a title, choose **Authentication Key**, paste
the key and select **Add SSH key**.

Test with `ssh -T git@github.com`. On first connection, compare the fingerprint
with [GitHub’s published fingerprints](https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints)
before accepting. Confirm that GitHub greets the account with access to Spatial Atlas.

### 3. Sign in to the GitHub Container Registry

Following the [Spatial Atlas container access guide](../docs/solutions/wayfinder_slam/quickstart.md#step-1---accessing-our-software-containers),
[create a personal access token (classic)](https://github.com/settings/tokens/new).
Give it a name and expiration, select only `read:packages`, then select
**Generate token**. Authorize it for the organization’s SSO if required.

Run this as the same user who will run `sa init`. Replace the example username
and paste the token at the password prompt.

```sh
docker login ghcr.io -u YOUR_GITHUB_USERNAME
```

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
