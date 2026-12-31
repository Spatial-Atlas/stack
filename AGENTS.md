# Building packages

## Core libraries without ROS

From the directory

`/home/$USER/workspace`

run the command

`./source/infrastructure/compilation/build_packages.sh source/ RelWithDebInfo 1 0 1 0 "package_1 package_2"`

where `package_1` and `package_2` are packages you want to build. They should be listed in order of dependency.

## ROS2 build

Source the ROS variables:

`source /opt/ros/${ROS_DISTRO}/setup.bash`

and from the directory

`/home/$USER/workspace/build/ros2_ws`

run the command to build:

`colcon build`

Then, if you want to run tests, use the command

`colcon test`

Note: the colcon workspace has a `colcon_defaults.yaml` where a few settings are defined.

## For all

Don't build workspaces in parallel.

- If you have made changes to core libraries, build the core workspace first, and then the ROS2 workspace.
- If you have made changes to ROS2 interfaces, build the ROS2 workspace directly.

# Coding guidelines

## General

- Don't commit and push code on your own. Wait for the human developer to look at the changes, commit and push themselves.
- Don't add empty/anonymous/`detail` namespaces.
- Don't write function names like `toString`. Always add a verb that describes what the function does unambiguously.
- Use algebraic notation for writing the names of kinematic entities like transformations, when it comes to variable and function names. It doesn't matter if the names don't fulfill the coding guidelines, we want clarity around coordinate frames to prevent pesky bugs. For example:
    - Don't write `robotToMapTransform`. Write `T_map_robot`.
    - Don't write `robotToMapPublisher`. Write `T_map_robotPublisher`.
    - Don't write `mapToEnuPoseCallback`. Write `T_enu_map`.
    - Don't write `acceleration`, Write `<reference_frame>_Accel_<frame>`
- No silent fallbacks: errors in the execution of a program should be propagated via return types (e.g. optional, error codes, etc). Silent failures are not acceptable. Recovery modes should be accompanied by a clear logging message in Warning level.
- No backwards compatibility hacks: if something changes, update all call sites.
- Idempotency and re-entrancy: whenever possible write functions that don't rely on state, so that they can be used.
- Readable code is better than prematurely optimized code
- Keep indirection low: don't create functions or classes for shallow tasks.
- Preserve timestamps: we write Robot Perception code, where processing is triggered by specific events such as the arrival of sensor data. We must preserve the timestamps that triggered events, so that estimates can be used for moving robots.

## Documentation

- Don't hard-wrap Markdown prose. Keep each paragraph on a single source line and let the editor or renderer handle visual wrapping. Preserve line breaks required by Markdown structure, such as lists, tables, and code blocks.

## Testing
- When writing unit tests, create constants for values that you will assert against later. This way we make it clear that those values are invariants, and we don't write them twice (which is more error-prone). Note: if the constants are only used in a test case, make them part of the test case's scope, and if not make them global or part of a test fixture.