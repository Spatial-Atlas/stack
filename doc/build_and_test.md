# Build and test

Run these commands in **Bash inside the [Dev Container](development_environment.md)**.
If you're still on the host, [open the container](development_environment.md#4-open-the-container) first.

For diagrams of the original implementation, see the
[archived workflow discussion](development_workflow.md).

## Run the workflow with sa

Use `sa` **inside the Dev Container** from any directory. The host installation
is separate. If `sa build --help` is unavailable, install the CLI in the
container with [Rust 1.90+ and Cargo](../cli/README.md#install-rust-on-ubuntu).

```bash
cargo install --locked --path "$HOME/workspace/source/cli"
```

For a first build and test run, execute these in order.

```bash
sa build
sa test
```

| Target | Build | Test |
| --- | --- | --- |
| `core` | `sa build core` builds the configured packages in order. | `sa test core` rebuilds with tests enabled, runs CTest and installs each successful package if enabled. |
| `ros2` | `sa build ros2` runs colcon using the installed core libraries. | `sa test ros2` tests the existing ROS 2 build and prints the verbose report. Rebuild first after changing ROS 2 code. |
| `all` (default) | Builds core, then ROS 2. | Tests core, then ROS 2. Requires an existing ROS 2 installation in the workspace. |

The CLI loads ROS 2 Jazzy for colcon. A failed core step stops the workflow.
ROS 2 test failures produce a nonzero exit status even when the report succeeds.

### Configure builds and tests

Edit [sa.toml](../sa.toml) at the monorepo root. The CLI reads
`$HOME/workspace/source/sa.toml` on each build or test, including dry runs.
You can preview changes immediately with `sa build --dry-run`.

The repository file and its ordered `build.core.packages` array are required.
Other fields use Rust defaults when omitted. No local file or CLI option
overrides these settings. Profiles and the old `build.jobs` key are no longer
accepted. Set `build.build_type` directly and use `jobs` under each workspace.

| Setting | Effect |
| --- | --- |
| `build.build_type` | Shared CMake type. Defaults to `RelWithDebInfo`. Also accepts `Debug`, `Release` and `MinSizeRel`. |
| `build.core.packages` | Nonempty list of unique package names in dependency order. The Bash script skips names it cannot find. |
| `build.core.install` | Install core libraries for downstream builds (default `true`). |
| `build.core.jobs` | Parallel compiler jobs per core package (default 4). |
| `build.ros2.jobs` | Parallel colcon package workers for build and test (default 4). Each worker can run multiple compiler processes. |

#### Generated ROS 2 defaults

When the target includes ROS 2, `sa build` and `sa test` generate
`build/ros2_ws/colcon_defaults.yaml` before invoking colcon. They create a
missing file and atomically replace changed content. Edit the TOML to keep
changes. Core-only commands, cleanup and dry runs leave the YAML untouched.

Under `[build.ros2]`, configure the following colcon settings.

| Key | Used by |
| --- | --- |
| `generator`, `build_shared_libs`, `build_testing` | CMake arguments for ROS 2 packages. Rebuild after changing them. |
| `symlink_install`, `packages_skip` | Colcon installation mode and build exclusions. |
| `event_handlers` | Both build and test output. |
| `ctest_args` | CTest arguments during ROS 2 tests. |
| `verbose_results` | Verbosity of `colcon test-result`. |

The CLI uses the container's `CMAKE_TOOLCHAIN_FILE` or the repository's
`infrastructure/compilation/cpp/toolchain.cmake` when unset. Changing the YAML
during `sa test` does not recompile existing ROS 2 binaries. After changing the
build type, run `sa build` before testing.

### Clean generated files

Preview the paths before running cleanup. All three commands accept `--dry-run`.

```bash
sa clean --dry-run
```

Use `sa clean core` for `build/plain_ws/{build,install}` or `sa clean ros2` for
`build/ros2_ws/{build,install,log}`. **`sa clean` removes both sets immediately**,
including any manually added files there. Source folders, the ROS source link
and `colcon_defaults.yaml` stay in place. Run `sa build` before testing again.

The following sections explain the underlying tools and manual commands.

## Why are there two builds?

The core C++ libraries can run independently of ROS 2. CMake configures their
build.

The ROS 2 packages use those libraries to build inter-connected systems. A tool called **colcon** builds and tests the ROS 2 packages together.

```mermaid
flowchart TD
    A["Core C++ libraries"] --> B["Build and install with build_packages.sh"]
    B --> C["build/plain_ws/install"]
    C -->|provides libraries| D["colcon build"]
    E["ROS 2 packages in source/middleware/ros"] --> D
    D --> F["colcon test"]
```

| What changed? | What to build |
| --- | --- |
| First build or changes to core libraries | Core libraries first, then ROS 2 |
| Only ROS 2 packages or interfaces | ROS 2 only, assuming core dependencies are installed |

**Run the two builds sequentially.**

## Check the workspace

```bash
cd "$HOME/workspace"
ls source/infrastructure/compilation/build_packages.sh
ls source/sa.toml
readlink -f build/ros2_ws/src/ros
```

The last command should resolve to `/home/sa-user/workspace/source/middleware/ros`.
If the build script is missing, run [`sa env` on the host](development_environment.md#check-the-active-workspace)
and confirm that the workspace contains the expected `monorepo/` checkout.
If the ROS source link is missing, check the container creation logs for errors in the
post-create scripts.

## Build the core libraries

The [build script](../infrastructure/compilation/build_packages.sh) processes
packages in the order supplied. It removes each selected package's previous
build directory before compiling.

The following command builds the simultaneous localization and mapping
(SLAM) library and its dependencies, then installs them with debug symbols
under `build/plain_ws/install/`.

```bash
cd "$HOME/workspace"
./source/infrastructure/compilation/build_packages.sh source/ RelWithDebInfo 1 0 0 0 \
  "logging licensing file_handling nabo pointmatcher kinematics_cpp sensors file_handling_flatbuffers slam" \
  "$(nproc)"
```

Wait for **All packages processed!** before starting the ROS 2 build.

The four numbers after `RelWithDebInfo` switch installation, tests, formatting
and linting on (1) or off (0), in that order. Use `1 1 0 0` to also run core tests.
Reduce the last argument to a
smaller number, such as `4`, if the compiler runs out of memory.
See the [build options](../infrastructure/compilation/README.md) for details.

## Build and test ROS 2

The container uses ROS 2 Jazzy. Direct colcon commands read the last workspace
YAML and do not refresh it from TOML. Container creation seeds it from the
[colcon template](../infrastructure/compilation/ros2/colcon_defaults.yaml.in).
Use `sa build ros2` to apply the current repository settings.

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/workspace/build/ros2_ws"
colcon build
```

After a successful build, load the workspace and run the tests.

```bash
source install/setup.bash
colcon test
colcon test-result --verbose
```

Check the final summary for failed tests and errors. The verbose report
identifies which tests need investigation.

If CMake cannot find a core library, check that its build and installation
succeeded and that `CMAKE_PREFIX_PATH` includes
`/home/sa-user/workspace/build/plain_ws/install`.
