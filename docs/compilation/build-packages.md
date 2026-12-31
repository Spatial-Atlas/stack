## How to Run the `build_packages.sh` Script

The `build_packages.sh` script is used to build, format, lint, and test all or selected CMake packages in the monorepo. Below are the instructions for running the script:

From the repository root, enter the script directory before running the examples:

```shell
cd infrastructure/compilation
```

### Usage
```shell
./build_packages.sh [MONOREPO_ROOT] [BUILD_TYPE] [INSTALL] [RUN_TESTS] [RUN_FORMATTER] [RUN_LINTER] [PACKAGE_SELECTION_LIST]
```

### Arguments
1. **MONOREPO_ROOT** (optional):
   - The root directory of the monorepo.
   - Default: Current directory (`.`).

2. **BUILD_TYPE** (optional):
   - The type of build (e.g., `Release`, `RelWithDebInfo`, `Debug`).
   - Default: `Release`.

3. **INSTALL** (optional):
   - Whether to install the built packages.
   - Set to `1` to enable, `0` to disable.
   - Default: `1` (enabled).

4. **RUN_TESTS** (optional):
   - Whether to run tests after building.
   - Set to `1` to enable, `0` to disable.
   - Default: `1` (enabled).

5. **RUN_FORMATTER** (optional):
   - Whether to run the code formatter.
   - Set to `1` to enable, `0` to disable.
   - Default: `1` (enabled).

6. **RUN_LINTER** (optional):
   - Whether to run the linter.
   - Set to `1` to enable, `0` to disable.
   - Default: `1` (enabled).

7. **PACKAGE_SELECTION_LIST** (optional):
   - A space-separated list of package names or paths to build.
   - If not provided, all packages will be built.
   - Example: `"package1 package2"` or `"source/libraries/data_structures source/systems/slam"`.

### Examples

#### Build All Packages
```shell
./build_packages.sh
```

#### Build Specific Packages in RelWithDebInfo mode
```shell
./build_packages.sh . RelWithDebInfo 1 1 1 1 "package1 package2"
```

#### Build Without Tests in Debug mode
```shell
./build_packages.sh . Debug 1 0
```

#### Build Without Formatter and Linter in Release mode
```shell
./build_packages.sh . Release 1 1 0 0
```

#### Build Without Installing Packages
```shell
./build_packages.sh . Release 0
```

### Notes
- Ensure the script has executable permissions:
  ```shell
  chmod +x build_packages.sh
  ```
- The script will automatically locate all `CMakeLists.txt` files in the monorepo root and process the corresponding packages.
- ROS packages (those with a `package.xml` file) are automatically skipped.