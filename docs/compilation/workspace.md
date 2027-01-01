# Set up the development workspace

The development container prepares separate workspaces for the core libraries and ROS 2 packages. Complete the [stack quickstart](../quickstart.md) to initialize the host workspace, start the container, and open a shell inside it.

The container uses this layout:

```text
$HOME/workspace/
├── source/                 # mounted repository checkout
│   └── workspace.toml       # core selection and ROS 2 exclusions
├── datasets/               # mounted host datasets
└── build/
    ├── plain_ws/           # core build and install outputs
    └── ros2_ws/            # ROS 2 source link, defaults, and colcon outputs
```

The container's post-create command installs the CLI from the checkout and runs `sa workspace setup`. It creates the core build and install directories, links `build/ros2_ws/src/ros` to the ROS packages under `source/middleware/ros`, and generates `build/ros2_ws/colcon_defaults.yaml` from the [colcon template](../../infrastructure/compilation/ros2/colcon_defaults.yaml.in). The build directory lives inside the container, so its contents are lost when the container is recreated; the mounted source and datasets remain on the host.

To set up the build workspace manually, inside the container, run `sa workspace setup` (or select `core` or `ros2`). ROS 2 setup regenerates colcon defaults and appends environment settings to `~/.bashrc` each time it runs.

## Build and test


Build both workspaces and run their tests:

```sh
sa workspace build
sa workspace test
```

Core libraries must be built before ROS 2 packages that depend on them. The combined build handles this order. After changing core libraries, rebuild before testing so ROS binaries use the updated libraries. For a change limited to ROS 2 packages, use `sa workspace build ros2` and then `sa workspace test ros2`.

The package selection lives in [workspace.toml](../../workspace.toml). Core package order matters because the build script does not resolve that order. The ROS 2 skip list applies to builds run through `sa`; direct colcon builds do not read it.

To inspect the cleanup plan before removing generated files, run:

```sh
sa workspace clean --dry-run
```

For targets, configuration validation, cleanup paths, and command behavior, see the [`sa workspace` CLI reference](../cli/README.md#set-up-build-test-and-clean-workspaces).
