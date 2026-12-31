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
sa init
source ~/.bashrc
```

`sa init` checks that Git and the Docker CLI run, clones the stack into `~/Spatial-Atlas/stack`, creates `~/Spatial-Atlas/datasets`, and configures the workspace environment. To choose another location, use `sa init --workspace /absolute/path` instead.

## 3. Start a development container

In the same host terminal, run:

```sh
sa container start
```

`sa container start` builds and starts the development container and runs its setup scripts. The first start can take a while. Docker daemon, image access, and GPU errors are reported during startup; resolve the reported issue and retry.

## 4. Open a container shell

Once startup completes, run on the host:

```sh
sa container shell
```

You now have a Bash shell in the development container at `/home/sa-user/workspace`. Host datasets in `$SPATIAL_ATLAS_DIR_PATH/datasets` are available at `/home/sa-user/workspace/datasets` inside it.

Open another container shell by running `sa container shell` in another host terminal. To leave a shell, run `exit`.

## 5. Stop and restart the container (optional)

To stop the container, run on the host:

```sh
sa container stop
```

Start it again with `sa container start`, then open a shell with `sa container shell`.

## Next steps

For all CLI commands, see the [CLI reference](cli/README.md#commands).

For prebuilt solution images, including workstation and robot deployment presets, continue with [Software Stack](software-stack.md). Those containers use the shared Docker Compose file; `sa container` manages the development container only.

To run localization and mapping with a prebuilt solution image, follow the [Wayfinder quickstart](solutions/wayfinder_slam/quickstart.md).
