# Development container

Use the Spatial Atlas CLI (`sa`) on the host to initialize the workspace and manage the development container. Follow the [stack quickstart](../quickstart.md) for setup and startup, and the [CLI reference](../cli/README.md#manage-the-development-container) for lifecycle commands. This guide describes the container configuration.

## Configuration

Post-create installs `sa` from the mounted checkout using Cargo and runs `sa workspace setup` for the core and ROS 2 workspaces. Commands installed with Cargo are available in Dev Container editor and CLI sessions through `/home/sa-user/.cargo/bin` on `PATH`.

[devcontainer.compose.yaml](../../.devcontainer/devcontainer.compose.yaml) defines the image build, runtime options, environment, and host mounts. [devcontainer.Dockerfile](../../.devcontainer/devcontainer.Dockerfile) defines the base development image. [devcontainer.json](../../.devcontainer/devcontainer.json) selects the Compose service and configures Dev Container features, VS Code preferences, host UID matching, and the post-create setup command.

Compose uses `SPATIAL_ATLAS_DIR_PATH` from the CLI-managed environment for the datasets mount; no manual export is needed. The repository is mounted at `/home/sa-user/workspace/source`, and datasets at `/home/sa-user/workspace/datasets`. Build outputs are stored in the container at `/home/sa-user/workspace/build` and are removed when the container is recreated.

The configuration enables NVIDIA GPU access and uses the host shell's `HOME` and `DISPLAY` for tooling and GUI mounts. Additional bind sources such as `~/.codex`, `~/.loki-shell`, and `/var/lib/coredumps` must already exist. Mounts marked optional are enabled by default; remove their entries if unused. All bind sources must exist because automatic host directory creation is disabled. For core dump setup, see the [host instructions](../cli/README.md#enable-the-collection-of-coredumps).

To validate Compose configuration from an initialized host terminal:

```sh
cd "$SPATIAL_ATLAS_DIR_PATH/stack"
docker compose -f .devcontainer/devcontainer.compose.yaml config --quiet
```

For editor integration, open that checkout in VS Code from the initialized host terminal and use **Dev Containers: Rebuild and Reopen in Container** after changing the configuration. Continue using `sa container dev start` for the CLI workflow; plain `docker compose up` does not install Dev Container features, match the host UID, or run the post-create setup.

For prebuilt workstation and robot deployment containers, see [Software Stack](../software-stack.md).
