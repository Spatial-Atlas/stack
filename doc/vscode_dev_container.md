# Open the Spatial Atlas Dev Container in VS Code

First time on this computer? Complete [steps 1–3 of the setup guide](development_environment.md)
and review the [additional host mounts](development_environment.md#additional-host-mounts).

## Open the workspace

- [VS Code for Linux](https://code.visualstudio.com/docs/setup/linux)
- [Dev Containers extension installation](https://code.visualstudio.com/docs/devcontainers/containers#_installation)

The extension reads the configuration in **dev_container/**.
The code you will edit appears under **source/** once connected.

Run `sa env` in a **host Bash terminal**. If the workspace path is wrong or
unset, [reload the workspace settings](development_environment.md#check-the-active-workspace)
and check again. Once the path is correct, launch VS Code from that terminal.

```bash
code "$SPATIAL_ATLAS_DIR_PATH/dev_container"
```

In VS Code, press **Ctrl+Shift+P** and choose **Dev Containers: Reopen in Container**.
Wait for the image build and workspace setup to finish. The lower-left status
bar shows the container connection. See [Developing inside a Container](https://code.visualstudio.com/docs/devcontainers/containers)
for the VS Code workflow.

## Check the connection

Open **Terminal → New Terminal** in the connected window.
[Verify the container](development_environment.md#5-verify-the-container)
before your [first build](build_and_test.md).

## Daily use

| Task | Action |
| --- | --- |
| Resume work | Reopen the container workspace from **File → Open Recent**, or repeat [Open the workspace](#open-the-workspace). |
| Edit or rebuild a package | Save the file under `source/` and run the package build inside the container. |
| Apply Dockerfile or mount changes | Run **Dev Containers: Rebuild Container** from the Command Palette. Keep work in the [mounted folders](development_environment.md#workspace-folders) so it survives recreation. |
| Stop the container | Close the connected window. If the container is still running, run `docker stop dev_container` on the host. |

## Troubleshooting

| Symptom | Check on the host |
| --- | --- |
| No prompt to reopen | Check the extension and confirm the open folder contains `.devcontainer/devcontainer.json`. Run the reopen command manually. |
| Missing source or invalid mount | Check the [mount paths](development_environment.md#workspace-folders). Fully quit VS Code and relaunch it from a shell where `sa env` shows the expected workspace. |
| Image access denied | Run `docker login ghcr.io` as the user who runs VS Code, then retry your original `sa init` command. |
| Docker or GPU error | Run `docker info` and `nvidia-smi`. Check that Docker lists the NVIDIA runtime. |
