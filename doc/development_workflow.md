# Development workflow commands and configuration

> **Historical snapshot.** This discussion predates the removal of profiles
> and the generation of colcon defaults by the CLI. See the
> [current configuration guide](build_and_test.md#configure-builds-and-tests)
> for supported settings and commands.

The current implementation has three distinct layers:

1. **Rust CLI** — determines which operations to execute, loads configuration, validates it and orchestrates execution.
2. **Bash compilation infrastructure** — discovers, builds, tests and installs core C++ packages.
3. **colcon** — discovers, builds and tests ROS 2 packages using its own configuration.

The introduction of `sa.toml` has made the first layer configurable. The underlying compilation infrastructure remains unchanged.

## 1. Overall architecture

```mermaid
flowchart TD
    A[sa build / sa test] --> B[workflow.rs]
    C[sa.toml] --> D[config.rs]
    E[Rust defaults] --> D
    D --> B

    B --> F[Core workflow]
    B --> G[ROS 2 workflow]

    F --> H[build_packages.sh]
    H --> I[build_package.sh]
    H --> J[test_package.sh]
    H --> K[install_package.sh]

    I --> L[CMake + Ninja]
    J --> M[CTest]
    K --> N[CMake install]

    G --> O[colcon]
    P[colcon_defaults.yaml] --> O
    Q[colcon_defaults.yaml.in] -->|Container creation| P

    O --> R[ROS 2 packages]

    S[sa clean] --> T[Rust filesystem operations]
```

The important thing to understand is that **`sa.toml` and `colcon_defaults.yaml` currently coexist as independent configuration sources**, with a limited amount of interaction between them.

---

## 2. Available commands

All development workflow commands are intended to run inside the Dev Container.

| Command | Behavior |
|---|---|
| `sa build` | Build core libraries followed by ROS 2 packages |
| `sa build core` | Build core libraries only |
| `sa build ros2` | Build ROS 2 packages only |
| `sa test` | Rebuild and test core libraries, then test ROS 2 packages |
| `sa test core` | Rebuild and test core libraries |
| `sa test ros2` | Test existing ROS 2 build |
| `sa clean` | Remove generated artifacts from both workspaces |
| `sa clean core` | Remove core build and installation artifacts |
| `sa clean ros2` | Remove ROS 2 build, installation and log artifacts |

All commands support:

```bash
--dry-run
--verbose
```

The `core`, `ros2` and `all` arguments select an operation target. They do not override configuration values.

---

## 3. What configuration files are involved?

There are currently several files that influence the development workflow.

| File | Responsibility | Read by |
|---|---|---|
| `source/sa.toml` | Shared development workflow settings | Rust CLI |
| `source/cli/src/config.rs` | Compiled defaults and configuration validation | Rust CLI |
| `.devcontainer/devcontainer.json` | Container environment variables and mounts | Dev Containers |
| `infrastructure/compilation/build_packages.sh` | Core compilation orchestration | Bash |
| `infrastructure/compilation/cpp/toolchain.cmake` | Compiler, linker and compilation options | CMake |
| Individual `CMakeLists.txt` | Package-specific build definitions | CMake |
| `infrastructure/compilation/ros2/colcon_defaults.yaml.in` | ROS 2 configuration template | Container initialization |
| `build/ros2_ws/colcon_defaults.yaml` | Effective ROS 2 workspace defaults | colcon |
| Individual `package.xml` | ROS package metadata and dependencies | colcon and ROS tooling |

We have centralized some of these settings in `sa.toml`, but there are still several places where compilation behavior is defined.

---

## 4. How `sa.toml` works

The current file is located at:

```text
source/sa.toml
```

Inside the Dev Container, this corresponds to:

```text
/home/sa-user/workspace/source/sa.toml
```

Its current contents are:

```toml
schema_version = 1

[build]
profile = "development"
jobs = 4

[build.core]
install = true

packages = [
    "logging",
    "licensing",
    "file_handling",
    "nabo",
    "pointmatcher",
    "kinematics_cpp",
    "sensors",
    "file_handling_flatbuffers",
    "slam",
]

[profiles.development]
build_type = "RelWithDebInfo"

[profiles.debug]
build_type = "Debug"

[profiles.release]
build_type = "Release"
```

### Configuration precedence

As requested, there are exactly two configuration layers for the Rust CLI.

```text
┌──────────────────────────────┐
│ sa.toml                      │  Higher priority
├──────────────────────────────┤
│ Rust defaults in config.rs   │  Lower priority
└──────────────────────────────┘
```

There is no support for:

- `sa.local.toml`
- `--jobs`
- `--profile`
- CLI package selection overrides
- User-specific configuration files

#### What happens when a value is missing?

Suppose the entire configuration file contains only:

```toml
[build]
jobs = 12
```

The resolved settings become:

| Setting | Effective value | Source |
|---|---|---|
| Profile | `development` | Rust |
| Build type | `RelWithDebInfo` | Rust |
| Jobs | `12` | TOML |
| Install | `true` | Rust |
| Packages | Default nine packages | Rust |

If the entire file is missing, the CLI emits a warning and uses the compiled defaults.

If the file exists but is invalid, execution stops.

### How Rust loads the configuration

Both `sa build` and `sa test` call:

```rust
let config = load_build_config(
    &root.join("source/sa.toml")
)?;
```

The implementation in `config.rs` performs the following operations:

```text
Read sa.toml
     │
     ▼
Deserialize using Serde
     │
     ▼
Validate schema version
     │
     ▼
Merge named profiles with Rust defaults
     │
     ▼
Resolve selected profile
     │
     ▼
Validate package selection
     │
     ▼
Produce BuildConfig
```

The resolved configuration is represented internally as:

```rust
pub(super) struct BuildConfig {
    pub build_type: String,
    pub jobs: NonZeroUsize,
    pub install: bool,
    pub packages: String,
}
```

The package array is converted into a space-separated string because that is the interface expected by the existing Bash script.

#### Validation currently implemented

| Invalid configuration | Result |
|---|---|
| Invalid TOML syntax | Error |
| Unsupported schema version | Error |
| Unknown configuration key | Error |
| Zero jobs | Error |
| Unknown profile | Error |
| Unsupported CMake build type | Error |
| Empty package selection | Error |
| Duplicate packages | Error |
| Invalid package name syntax | Error |
| Incorrect setting type | Error |

Validation occurs before either workspace starts building.

---

## 5. How `sa build` works

### 5.1. Workspace resolution

The command first resolves:

```rust
let root = home.join("workspace");
```

Resulting in:

```text
/home/sa-user/workspace/
```

It also checks that the compilation script exists.

```text
workspace/
├── source/
│   ├── sa.toml
│   └── infrastructure/
│       └── compilation/
│           └── build_packages.sh
└── build/
    ├── plain_ws/
    └── ros2_ws/
```

This allows developers to execute the command from any directory inside the container.

The host environment variable `SPATIAL_ATLAS_DIR_PATH` is not involved in this operation. It has already served its purpose when the container mounts were established.

### 5.2. `sa build core`

Using the current `sa.toml`, I verified that the generated command is equivalent to:

```bash
cd "$HOME/workspace"

./source/infrastructure/compilation/build_packages.sh \
    source/ \
    RelWithDebInfo \
    1 \
    0 \
    0 \
    0 \
    "logging licensing file_handling nabo pointmatcher kinematics_cpp sensors file_handling_flatbuffers slam" \
    4
```

#### Where does every argument come from?

| Position | Argument | Current value | Source |
|---|---|---|---|
| 1 | Monorepo root | `source/` | Rust |
| 2 | Build type | `RelWithDebInfo` | `sa.toml` profile |
| 3 | Install | `1` | `build.core.install` |
| 4 | Run tests | `0` | Selected command |
| 5 | Run formatter | `0` | Rust |
| 6 | Run linter | `0` | Rust |
| 7 | Package selection | Nine packages | `build.core.packages` |
| 8 | Parallel jobs | `4` | `build.jobs` |

The Rust code that constructs this command is:

```rust
let mut core = Command::new(root.join(BUILD_SCRIPT));

core.current_dir(&root).args([
    "source/",
    &config.build_type,
    if config.install { "1" } else { "0" },
    if test { "1" } else { "0" },
    "0",
    "0",
    &config.packages,
]);

core.arg(config.jobs.to_string());
```

Rust passes these arguments directly to the Bash executable.

#### What happens inside Bash?

`build_packages.sh` performs the following:

1. Searches for `CMakeLists.txt` files.
2. Excludes directories containing `package.xml`.
3. Identifies core packages by directory name.
4. Selects packages listed in the supplied argument.
5. Orders them according to the supplied list.
6. Processes each package sequentially.

For each selected package:

```mermaid
flowchart TD
    A[Select package] --> B[Delete existing package build directory]
    B --> C[Configure CMake]
    C --> D[Compile with Ninja]
    D --> E{Testing enabled?}
    E -->|Yes| F[Run CTest]
    E -->|No| G{Install enabled?}
    F --> G
    G -->|Yes| H[Install package]
    G -->|No| I[Next package]
    H --> I
```

#### What is passed to CMake?

The existing `build_package.sh` constructs a command approximately equivalent to:

```bash
cmake \
    -G Ninja \
    -S <package_source_directory> \
    -B <package_build_directory> \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DBUILD_TESTING=0 \
    -DCMAKE_INSTALL_PREFIX=<install_directory> \
    -DCMAKE_TOOLCHAIN_FILE=<toolchain_file>
```

Followed by:

```bash
cmake --build <package_build_directory> --parallel 4
```

And, if installation is enabled:

```bash
cmake --install <package_build_directory>
```

#### Additional environment variables

The Bash compilation scripts also read several environment variables directly.

| Environment variable | Purpose |
|---|---|
| `CMAKE_TOOLCHAIN_FILE` | Compiler toolchain selection |
| `CMAKE_PREFIX_PATH` | CMake dependency lookup |
| `SPATIAL_ATLAS_LICENSE_EXPIRATION_DATE` | Licensing configuration |
| `SPATIAL_ATLAS_LICENSE_WARNING_DAYS` | Licensing configuration |
| `SPATIAL_ATLAS_LOG_WATERMARK` | Logging configuration |

These are outside the Rust configuration resolution mechanism.

The two-layer configuration policy currently applies to the settings managed by the Rust CLI. It does not eliminate inherited environment variables consumed independently by the underlying tools.

### 5.3. `sa build ros2`

The ROS 2 workflow follows a different execution path.

First, Rust verifies the existence of:

```text
build/ros2_ws/colcon_defaults.yaml
build/ros2_ws/src/ros/
```

Then it starts a Bash process in the ROS 2 workspace and executes the equivalent of:

```bash
cd "$HOME/workspace/build/ros2_ws"

source /opt/ros/jazzy/setup.bash

colcon build --parallel-workers 4
```

The ROS distribution is currently defined in `config.rs`:

```rust
pub const ROS_SETUP: &str =
    "/opt/ros/jazzy/setup.bash";
```

The number of workers comes from `sa.toml`.

**Currently, `build.jobs` is the only `sa.toml` setting passed to the ROS 2 build.**

Everything else is controlled by colcon and the ROS packages themselves.

| Setting | Source |
|---|---|
| Parallel package workers | `sa.toml` |
| ROS distribution | `config.rs` |
| Build type | `colcon_defaults.yaml` |
| Build generator | `colcon_defaults.yaml` |
| Toolchain | `colcon_defaults.yaml` |
| Test compilation | `colcon_defaults.yaml` |
| Excluded packages | `colcon_defaults.yaml` |
| Package dependencies | `package.xml` |
| Individual compilation options | `CMakeLists.txt` |

---

### 5.4. `sa build`

Running the command without a target:

```bash
sa build
```

Is equivalent, in execution order, to:

```bash
sa build core
sa build ros2
```

With an additional prerequisite check before beginning the core build.

```text
Resolve workspace
        │
Load sa.toml
        │
Validate ROS workspace
        │
Build core libraries
        │
Install core libraries, if enabled
        │
Build ROS 2 packages
```

A failed core build prevents the ROS 2 build from starting.

The two workspaces are processed sequentially, following your repository guidelines.

---

## 6. What happens to `colcon_defaults.yaml`?

This is particularly important because the current configuration is distributed between two files.

### 6.1. The template

The version-controlled template is located at:

```text
source/infrastructure/compilation/ros2/colcon_defaults.yaml.in
```

Its current contents are:

```yaml
build:
  symlink-install: false

  cmake-args:
    - -GNinja
    - -DCMAKE_BUILD_TYPE=RelWithDebInfo
    - -DBUILD_SHARED_LIBS=OFF
    - -DBUILD_TESTING=ON
    - -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}

  event-handlers:
    - console_cohesion+
    - status+
    - summary+
    - desktop_notification+

  packages-skip:
    - logging_ros1_msgs
    - pointmatcher_ros1
    - slam_ros1

test:
  event-handlers:
    - console_cohesion+
    - status+
    - summary+
    - desktop_notification+

  ctest-args:
    - --output-on-failure

test-result:
  verbose: true
```

### 6.2. When is it generated?

During Dev Container initialization, the following script runs:

```text
.devcontainer/scripts/post_create/set_up_ros2_ws.sh
```

It determines the toolchain file and executes:

```bash
envsubst < "${COLCON_DEFAULTS_TEMPLATE}" \
    > "${WORKSPACE_DIR}/colcon_defaults.yaml"
```

The resulting file is:

```text
build/ros2_ws/colcon_defaults.yaml
```

The environment variable substitution produces the actual toolchain argument:

```yaml
- -DCMAKE_TOOLCHAIN_FILE=/home/sa-user/workspace/source/infrastructure/compilation/cpp/toolchain.cmake
```

I checked the generated file in your current workspace. It matches the template after toolchain substitution.

### 6.3. How does colcon receive it?

Rust starts colcon with its working directory set to:

```text
/home/sa-user/workspace/build/ros2_ws
```

The installed `colcon-defaults` extension automatically discovers the workspace's `colcon_defaults.yaml`.

There is no need for Rust to explicitly pass its filename.

```mermaid
flowchart TD
    A[Dev Container creation] --> B[set_up_ros2_ws.sh]
    C[colcon_defaults.yaml.in] --> B
    D[CMAKE_TOOLCHAIN_FILE] --> B
    B --> E[colcon_defaults.yaml]

    F[sa build ros2] --> G[colcon build]
    H[sa.toml jobs] --> G
    E --> G

    G --> I[ROS 2 compilation]
```

### 6.4. Does `sa` modify the file?

No.

| Operation | Effect on `colcon_defaults.yaml` |
|---|---|
| `sa init` | None |
| `sa env` | None |
| `sa build core` | None |
| `sa build ros2` | Checks existence. Colcon reads it. |
| `sa test ros2` | Checks existence. Colcon reads it. |
| `sa clean` | Preserves it |
| Changing `sa.toml` | None |
| Changing `colcon_defaults.yaml.in` | No immediate effect |
| Running the ROS post-create script | Regenerates it |

This means that changing the template requires regenerating the workspace defaults before the change takes effect.

Editing the generated file directly can affect subsequent builds, but those edits may be overwritten during container recreation.

---

## 7. How `sa test` works

Testing is currently asymmetric between the two workspaces.

### 7.1. `sa test core`

Runs the same compilation script as `sa build core`, with the testing flag enabled.

```bash
./source/infrastructure/compilation/build_packages.sh \
    source/ \
    RelWithDebInfo \
    1 \
    1 \
    0 \
    0 \
    "logging licensing file_handling nabo pointmatcher kinematics_cpp sensors file_handling_flatbuffers slam" \
    4
```

Notice the fourth argument.

| Argument | `sa build core` | `sa test core` |
|---|---|---|
| Install | `1` | `1` |
| Run tests | `0` | `1` |
| Format | `0` | `0` |
| Lint | `0` | `0` |

This translates into:

```bash
-DBUILD_TESTING=1
```

After compilation, `test_package.sh` runs:

```bash
ctest \
    --test-dir <package_build_directory> \
    --output-on-failure
```

The script stops on the first failed package operation.

**Running `sa test core` currently deletes and rebuilds every selected core package.** This happens even if you have just executed `sa build`.

### 7.2. `sa test ros2`

ROS 2 testing assumes a previous successful build.

Rust checks that this file exists:

```text
build/ros2_ws/install/setup.bash
```

The commands executed are equivalent to:

```bash
cd "$HOME/workspace/build/ros2_ws"

source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon test \
    --return-code-on-test-failure \
    --parallel-workers 4

colcon test-result --verbose
```

The environment is sourced for both colcon invocations.

The report runs even if the test execution returns a failure. Rust preserves the failure status so CI can detect it.

`colcon_defaults.yaml` additionally supplies:

```yaml
test:
  ctest-args:
    - --output-on-failure
```

And the configured event handlers.

#### Why doesn't ROS 2 testing rebuild?

Because the ROS 2 defaults already enable test compilation:

```yaml
- -DBUILD_TESTING=ON
```

Core compilation currently disables it during a normal build.

### 7.3. `sa test`

The combined workflow is:

```text
Check ROS 2 installation
          │
Rebuild and test core
          │
Install successful core packages
          │
Run existing ROS 2 tests
          │
Print ROS 2 test results
```

There is a potential consistency issue here. A new core installation can be tested against ROS 2 binaries compiled against an earlier core installation.

The implementation does not currently detect whether the ROS 2 workspace requires rebuilding.

---

## 8. How `sa clean` works

Cleanup is implemented entirely in Rust.

It does not read `sa.toml` or invoke Bash.

The paths are explicitly defined in `workflow.rs`.

```rust
if selection.target != Target::Ros2 {
    outputs.extend([
        "build/plain_ws/build",
        "build/plain_ws/install",
    ]);
}

if selection.target != Target::Core {
    outputs.extend([
        "build/ros2_ws/build",
        "build/ros2_ws/install",
        "build/ros2_ws/log",
    ]);
}
```

#### What gets removed?

| Directory | `clean core` | `clean ros2` | `clean` |
|---|:---:|:---:|:---:|
| `plain_ws/build` | ✓ | | ✓ |
| `plain_ws/install` | ✓ | | ✓ |
| `ros2_ws/build` | | ✓ | ✓ |
| `ros2_ws/install` | | ✓ | ✓ |
| `ros2_ws/log` | | ✓ | ✓ |
| `ros2_ws/src` | | | |
| `ros2_ws/colcon_defaults.yaml` | | | |
| `source` | | | |
| `datasets` | | | |
| `customers` | | | |

The CLI checks the selected paths for unexpected symbolic links or files before beginning deletion.

You can preview the operation with:

```bash
sa clean --dry-run
```

Cleanup executes immediately without confirmation when `--dry-run` is omitted.

I would keep the cleanup paths independent of the build configuration to prevent an erroneous configuration value from redirecting deletion toward unrelated directories.

---

## 9. What happens if we change `sa.toml`?

This is probably the easiest way to understand the current limitations.

Suppose we change:

```toml
[build]
profile = "debug"
jobs = 12

[build.core]
install = false
packages = ["logging", "licensing"]
```

And execute:

```bash
sa build
```

#### Core compilation

```bash
./source/infrastructure/compilation/build_packages.sh \
    source/ Debug 0 0 0 0 \
    "logging licensing" 12
```

#### ROS 2 compilation

```bash
colcon build --parallel-workers 12
```

The resulting effective settings would be:

| Setting | Core | ROS 2 |
|---|---|---|
| Build type | Debug | RelWithDebInfo |
| Parallelism | 12 compiler jobs | 12 package workers |
| Installation | Disabled | Enabled through colcon |
| Testing | Disabled | Enabled |
| Package selection | Logging and licensing | All eligible ROS 2 packages |
| Generator | Ninja | Ninja |

The ROS 2 build could fail or use previously installed core libraries because installation was disabled.

This configuration is currently syntactically valid. The CLI does not validate whether the combination makes sense across both workspaces.

---

## 10. Existing limitations

### 10.1. Configuration is fragmented

**Priority: High**

The project has multiple sources of compilation settings.

| Setting | Current owners |
|---|---|
| Build type | `sa.toml`, Rust defaults, colcon YAML |
| Generator | Bash, colcon YAML |
| Parallelism | `sa.toml`, Rust defaults, underlying tools |
| Testing enabled | Rust command selection, colcon YAML |
| Toolchain | Container environment, Bash, colcon template |
| Package selection | `sa.toml`, Rust defaults, colcon YAML |
| Build directories | Rust, Bash, container scripts |

Changing a profile currently affects only half of the compilation workflow.

### 10.2. Core builds are never incremental

**Priority: High**

`build_packages.sh` unconditionally deletes the existing package build directory.

```bash
if [ -d "$package_build_dir" ]; then
    rm -r "$package_build_dir"
fi
```

Consequences:

- Repeated builds trigger recompilation.
- Much of Ninja's incremental build functionality is lost.
- Testing is unnecessarily expensive.
- Switching between build and test operations recreates build directories.

### 10.3. Package ordering is manual

**Priority: High**

The package list in `sa.toml` is an ordered list.

```toml
packages = [
    "logging",
    "licensing",
    "file_handling",
    # ...
]
```

Rust validates names and duplicates, but does not resolve dependencies.

The Bash script also silently skips packages it cannot discover.

For example, a syntactically valid typo such as:

```toml
packages = ["loging"]
```

Could result in no matching package being built and the Bash script still reporting success.

### 10.4. Build and test are coupled

**Priority: High**

Core and ROS 2 provide different semantics.

| Operation | Core | ROS 2 |
|---|---|---|
| Build test executables during normal build | No | Yes |
| Rebuild when running tests | Yes | No |
| Install during testing | Depending on TOML | No |
| Aggregate test results | Limited | Yes |

There is currently no reliable way to build core tests once and execute them repeatedly through the CLI.

### 10.5. Parallelism has different meanings

**Priority: Medium**

```toml
jobs = 4
```

Means four compiler jobs for core:

```bash
cmake --build ... --parallel 4
```

For ROS 2, it means four concurrent package workers:

```bash
colcon build --parallel-workers 4
```

Each package worker may itself launch a parallel compilation.

Consequently, `jobs = 4` does not necessarily limit ROS compilation to four compiler processes. This can produce unexpectedly high memory consumption.

### 10.6. Limited ROS 2 configuration

**Priority: Medium**

There is currently no `[build.ros2]` section.

Developers cannot configure the following through `sa.toml`:

- Selected ROS packages.
- Excluded ROS packages.
- ROS-specific worker counts.
- Symlink installation.
- Additional CMake arguments.
- Colcon event handlers.
- ROS test configuration.

These remain under colcon's ownership.

### 10.7. Generated colcon configuration can become stale

**Priority: Medium**

The template is processed during container initialization.

The CLI does not check whether:

- The template has changed.
- The generated file matches its template.
- The toolchain location is still correct.
- The YAML is semantically compatible with the selected TOML profile.

It checks that the file exists.

### 10.8. `--dry-run` provides partial visibility

**Priority: Medium**

For example:

```bash
sa build --dry-run
```

Currently produces:

```text
source/infrastructure/compilation/build_packages.sh "source/" "RelWithDebInfo" "1" "0" "0" "0" "logging licensing file_handling nabo pointmatcher kinematics_cpp sensors file_handling_flatbuffers slam" "4"
colcon build --parallel-workers 4
```

It shows the commands Rust intends to execute.

It does not expand the underlying Bash compilation commands, show the effective colcon defaults, resolve package dependencies, or verify the full ROS workspace prerequisites.

---

## 11. What I would improve next

Before migrating more Bash code to Rust, I would address configuration ownership and workflow consistency.

### Priority 1 — Establish a unified configuration

Extend `sa.toml` to distinguish shared and workspace-specific settings.

For example:

```toml
schema_version = 1

[build]
profile = "development"

[build.core]
jobs = 8
install = true
packages = [
    "logging",
    "licensing",
    "file_handling",
    "nabo",
    "pointmatcher",
    "kinematics_cpp",
    "sensors",
    "file_handling_flatbuffers",
    "slam",
]

[build.ros2]
parallel_workers = 2
symlink_install = false

packages_skip = [
    "logging_ros1_msgs",
    "pointmatcher_ros1",
    "slam_ros1",
]

[profiles.development]
build_type = "RelWithDebInfo"
build_tests = true

[profiles.debug]
build_type = "Debug"
build_tests = true

[profiles.release]
build_type = "Release"
build_tests = false
```

This is a proposed future schema.

### Priority 2 — Establish one owner for shared build settings

I would investigate generating the relevant colcon configuration from `sa.toml`.

```mermaid
flowchart TD
    A[sa.toml] --> B[Rust configuration loader]
    C[Rust defaults] --> B
    B --> D[Resolved build configuration]
    D --> E[Core Bash arguments]
    D --> F[Generated colcon defaults]
    E --> G[CMake]
    F --> H[colcon]
```

This could preserve your existing Bash scripts and direct colcon workflows while synchronizing shared configuration.

Native colcon-specific settings could remain in the YAML template, provided ownership of each setting is unambiguous.

### Priority 3 — Make core builds incremental

Remove the unconditional deletion of build directories, account for incompatible CMake cache changes and reserve destructive cleanup for `sa clean`.

### Priority 4 — Separate build from test

Enable the following consistent behavior across both workspaces:

```bash
sa build    # Compile libraries and configured test executables
sa test     # Execute existing tests
sa clean    # Remove generated artifacts
```

---

## Final assessment

The current implementation successfully simplifies the developer interface. Developers no longer need to memorize long Bash commands, manually select build flags, navigate between build workspaces or remember the correct testing sequence.

The underlying architecture still has three separate decision makers:

- Rust determines workflow execution and core build settings.
- Bash determines core compilation behavior.
- Colcon YAML determines most ROS 2 compilation behavior.

**The next architectural improvement I would prioritize is making `sa.toml` the authoritative source for shared build configuration across both workspaces.** We can accomplish that without immediately rewriting the Bash infrastructure, and it would resolve several of the most important inconsistencies in the current implementation.
