# Stack quickstart

Use the Spatial Atlas CLI (`sa`) to prepare a workspace and launch the development container.

## 1. Prepare your host

The current development container targets Linux x86-64 with an NVIDIA GPU. Install Git, Docker Engine with access for your regular user, the NVIDIA driver and Container Toolkit, and the Dev Container CLI. See the [host setup instructions](cli/README.md#additional-tools) if any are missing.

Install `sa` on the host:

```sh
curl -fsSL https://github.com/Spatial-Atlas/stack/raw/refs/heads/main/cli/install.sh -o install-sa.sh
sh install-sa.sh
```

## 2. Initialize the workspace

Run these commands in a **Bash terminal on the host**:

```sh
sa host init
source ~/.bashrc
```

This command checks that Git and the Docker CLI run, clones the stack into `~/Spatial-Atlas/stack`, creates `~/Spatial-Atlas/datasets`, and configures the workspace environment. To choose another location, use `sa host init --workspace /absolute/path` instead.

## 3. Start a development container

Choose either the CLI or VS Code workflow below. Both use the same development container configuration.

### Option A: CLI

In the same host terminal, run:

```sh
sa container dev start
```

This command builds and starts the development container and runs its setup scripts. The first start can take a while. Docker daemon, image access, and GPU errors are reported during startup; resolve the reported issue and retry.

### Option B: VS Code

Install [VS Code](https://code.visualstudio.com/) and its [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers). After completing workspace initialization above, with `SPATIAL_ATLAS_DIR_PATH` set, launch VS Code as usual. Use **File > Open Folder** to open the `stack` checkout inside your workspace (`~/Spatial-Atlas/stack` by default).

Open the Command Palette (`Ctrl+Shift+P`) and select **Dev Containers: Reopen in Container**. VS Code builds and starts the container, runs the setup scripts, and connects the editor to it. The first start can take a few minutes. You can follow the build in the progress notification's log. See the [VS Code Dev Containers guide](https://code.visualstudio.com/docs/devcontainers/containers) for more details.

If you change the container configuration, and want to re-launch the Dev Container withh these changes, use **Dev Containers: Rebuild and Reopen in Container** to apply the changes.

## 4. Open a container shell

With VS Code connected to the container, use **Terminal > New Terminal** to open a shell inside it. For the CLI workflow, run on the host once startup completes:

```sh
sa container dev shell
```

The repository is available in the development container at `/home/sa-user/workspace/source`, with build outputs at `/home/sa-user/workspace/build`. Host datasets in `$SPATIAL_ATLAS_DIR_PATH/datasets` are available at `/home/sa-user/workspace/datasets` inside it.

Open another container shell by running `sa container dev shell` in another host terminal. To leave a shell, run `exit`.

## 5. Stop and restart the container (optional)

Closing the VS Code window stops the container in the editor workflow. To stop the container from the CLI, run on the host:

```sh
sa container dev stop
```

Start it again with `sa container dev start`, then open a shell with `sa container dev shell`, or reopen the checkout in VS Code and select **Dev Containers: Reopen in Container**.

## Next steps

To build and test the code, follow [Set up the development workspace](compilation/workspace.md). For all CLI commands, see the [CLI reference](cli/README.md#commands).

For prebuilt solution images, including workstation and robot deployment presets, continue with [Software Stack](software-stack.md). Use `sa container runtime` to manage those containers through the shared Docker Compose file.

To run localization and mapping with a prebuilt solution image, follow the [Wayfinder quickstart](solutions/wayfinder_slam/quickstart.md).
