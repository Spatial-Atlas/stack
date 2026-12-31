# Spatial Atlas CLI development

For host prerequisites, installation and commands, see the [CLI guide](quickstart.md).

## Pre-requisites (Host)

### Install Rust tooling

On a host without Rust, run the [official Rust installer](https://rust-lang.org/tools/install/) and choose the default installation.

`rustup` configures your shell to load Cargo (the Rust package manager) in future sessions.

## Building and testing

From the repository root, enter the CLI directory:

```sh
cd cli
```

Build the debug binary at `target/debug/sa`, or build an optimized release binary at `target/release/sa`:

```sh
cargo build --locked
cargo build --release --locked
```

Run the CLI directly during development, or run its tests:

```sh
cargo run -- env
cargo test --locked
```

Format the code, check formatting without changing files, and run Clippy on all targets with warnings treated as errors:

```sh
cargo fmt
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
```

If the formatting or Clippy commands are unavailable, install their components with `rustup component add rustfmt clippy`.

## Installing and uninstalling

Install the CLI with

```sh
cargo install --path .
```

Uninstall it with

```sh
cargo uninstall sa
```

## Releasing new versions

To publish a CLI release, run **Release CLI** manually from GitHub Actions and select the branch to release. The workflow reads the version from that commit’s `cli/Cargo.toml`, tests and builds both architectures, and creates a matching `sa-v<version>` tag and GitHub Release. It fails if the tag already exists.